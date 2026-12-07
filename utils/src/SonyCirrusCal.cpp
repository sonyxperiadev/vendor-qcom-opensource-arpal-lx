/* SPDX-License-Identifier: BSD-3-Clause-Clear
 * Copyright (C) 2026 Pavel Dubrova <pashadubrova@gmail.com>
 *
 * Sony speaker calibration for Cirrus Logic smart PAs (CS35L41, CS35L45).
 *
 * The amps run a "Protection" (CSPL) firmware on their own DSP, which needs
 * the speaker DC resistance measured at the factory, kept in the MiscTA.
 * The kernel does not download the firmware, so PAL has to:
 *  - read the factory calibration (CAL_R, CAL_STATUS, CAL_CHECKSUM) of each
 *    amp from TA,
 *  - download the Protection firmware to each amp and write the calibration
 *    to the firmware's controls before its DSP boots,
 *  - play a buffer of silence on the speaker so that the booted DSP starts,
 *    and check that it took the calibration.
 *
 * TA units, little-endian in TA, big-endian in the DSP controls:
 *   4703-4705  first amp ("L")
 *   4709-4711  second amp ("R", or the only amp on mono devices)
 *
 * Amp controls are named "[L |R ]DSP1 ...": a device has either unprefixed
 * (mono) or L/R prefixed controls, both are tried. The two amps differ:
 *   CS35L45  "DSP1 Boot Switch" boots the DSP once the calibration is
 *            written; "DACPCM Source" = DSP_TX1.
 *   CS35L41  no boot switch, the DSP boots with the first stream; "DSP Booted"
 *            is cleared before the download, "PCM Source" = DSP, and the DSP
 *            is kept awake with "Hibernate Force Wake" while it is accessed.
 *            The result is only reported, not checked.
 *
 * Without a calibration in TA (or without libmiscta) the firmware is still
 * downloaded and booted, uncalibrated, so the amps always come up. It is
 * downloaded once the boot has completed: earlier the ADSP may not open the
 * speaker graph for the silence stream.
 *
 * Built with the soong config variable pal.cirrus_cal. Everything is a
 * no-op when the sound card has no Cirrus DSP controls ("DSP1 Preload Switch").
 */

#define LOG_TAG "PAL: SonyCirrusCal"

#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <cutils/properties.h>
#include <dlfcn.h>
#include <tinyalsa/asoundlib.h>

#include "PalApi.h"
#include "PalCommon.h"
#include "ResourceManager.h"
#include "SonyCirrusCal.h"

namespace {

constexpr char kMisctaLib[] = "libmiscta.so";
constexpr int kMtSuccess = 0;

typedef int (*miscta_get_unit_size_fn)(uint32_t id, uint32_t *size);
typedef int (*miscta_read_unit_fn)(uint32_t id, void *buf, uint32_t *size);

constexpr char kFwProtection[] = "Protection";

constexpr char kCtlBoot[] = "DSP1 Boot Switch";
constexpr char kCtlPreload[] = "DSP1 Preload Switch";
constexpr char kCtlFirmware[] = "DSP1 Firmware";

/* CS35L45 */
constexpr char kCtlDacpcmSource[] = "DACPCM Source";
constexpr char kDacpcmDsp[] = "DSP_TX1";

/* CS35L41 */
constexpr char kCtlDspBooted[] = "DSP Booted";
constexpr char kCtlPcmSource[] = "PCM Source";
constexpr char kPcmSourceDsp[] = "DSP";
constexpr char kCtlForceWake[] = "Hibernate Force Wake";

constexpr char kCtlCsplEnable[] = "DSP1 Protection cd CSPL_ENABLE";
constexpr char kCtlCsplState[] = "DSP1 Protection cd CSPL_STATE";
constexpr char kCtlCalR[] = "DSP1 Protection cd CAL_R";
constexpr char kCtlCalStatus[] = "DSP1 Protection cd CAL_STATUS";
constexpr char kCtlCalChecksum[] = "DSP1 Protection cd CAL_CHECKSUM";
constexpr char kCtlCalSetStatus[] = "DSP1 Protection cd CAL_SET_STATUS";
constexpr char kCtlCalRSelected[] = "DSP1 Protection cd CAL_R_SELECTED";

/*
 * sndDevName custom config of the speaker in the resourcemanager xml; without
 * it PAL uses the speaker's default sndDevName.
 */
constexpr char kKeySilence[] = "sony-cirrus-speaker-calibration";

/* TA unit of CAL_R of each amp; CAL_STATUS and CAL_CHECKSUM follow it. */
constexpr uint32_t kTaCalR[] = { 4703, 4709 };

constexpr uint32_t kCsplEnabled = 1;
constexpr uint32_t kCsplStateRunning = 0;
constexpr uint32_t kCalSetStatusApplied = 2;

constexpr int kFwSettleMs = 500;        /* after the firmware download */
constexpr int kBootPollMs = 1000;       /* boot completion poll */

/* silence played once the DSPs are booted */
constexpr uint32_t kSilenceRate = 48000;
constexpr size_t kSilenceBufSize = 16384;

/* A DSP coefficient: 4 bytes, big-endian, all 0xff when unknown. */
struct Be32 {
    uint8_t b[4] = { 0xff, 0xff, 0xff, 0xff };
};

struct SpkCal {
    Be32 r;
    Be32 status;
    Be32 checksum;
};

enum { SPK_FIRST = 0, SPK_SECOND = 1, SPK_COUNT = 2 };

uint32_t be32ToU32(const Be32 &v) {
    return ((uint32_t)v.b[0] << 24) | ((uint32_t)v.b[1] << 16) |
           ((uint32_t)v.b[2] << 8) | v.b[3];
}

bool be32Unset(const Be32 &v) {
    return be32ToU32(v) == 0xffffffff;
}

bool calUnset(const SpkCal &spk) {
    return be32Unset(spk.r) || be32Unset(spk.status) || be32Unset(spk.checksum);
}

/* ---- TA ---- */

/* Factory calibration of each amp; fields TA does not have stay unset. */
bool readTaCal(std::vector<SpkCal> *cal) {
    miscta_get_unit_size_fn getUnitSize;
    miscta_read_unit_fn readUnit;
    void *lib;

    cal->assign(SPK_COUNT, SpkCal());

    lib = dlopen(kMisctaLib, RTLD_NOW);
    if (!lib) {
        PAL_INFO(LOG_TAG, "%s not available: %s", kMisctaLib, dlerror());
        return false;
    }

    getUnitSize = (miscta_get_unit_size_fn)dlsym(lib, "miscta_get_unit_size");
    readUnit = (miscta_read_unit_fn)dlsym(lib, "miscta_read_unit");
    if (!getUnitSize || !readUnit) {
        PAL_ERR(LOG_TAG, "%s: missing symbols", kMisctaLib);
        dlclose(lib);
        return false;
    }

    for (int spk = 0; spk < SPK_COUNT; spk++) {
        SpkCal &spkCal = (*cal)[spk];
        std::vector<Be32 *> fields = { &spkCal.r, &spkCal.status, &spkCal.checksum };

        for (size_t f = 0; f < fields.size(); f++) {
            std::vector<uint8_t> buf(sizeof(Be32::b));
            uint32_t id = kTaCalR[spk] + f;
            uint32_t size = 0;
            int ret;

            ret = getUnitSize(id, &size);
            if (ret != kMtSuccess || size != buf.size()) {
                PAL_INFO(LOG_TAG, "unit %u: ret %d size %u", id, ret, size);
                continue;
            }

            ret = readUnit(id, buf.data(), &size);
            if (ret != kMtSuccess || size != buf.size()) {
                PAL_ERR(LOG_TAG, "unit %u: read ret %d size %u", id, ret, size);
                continue;
            }

            for (size_t b = 0; b < buf.size(); b++)
                fields[f]->b[b] = buf[buf.size() - 1 - b];
        }

        PAL_INFO(LOG_TAG, "TA spk%d: R 0x%x status 0x%x checksum 0x%x", spk + 1,
                 be32ToU32(spkCal.r), be32ToU32(spkCal.status), be32ToU32(spkCal.checksum));
    }

    dlclose(lib);

    return true;
}

/* ---- amp controls ---- */

std::string ampCtlName(const char *amp, const char *what) {
    return amp ? std::string(amp) + " " + what : std::string(what);
}

/* amp control "[<amp> ]<what>" */
struct mixer_ctl *ampCtl(struct mixer *hw, const char *amp, const char *what,
                         bool quiet = false) {
    std::string name = ampCtlName(amp, what);
    struct mixer_ctl *ctl = mixer_get_ctl_by_name(hw, name.c_str());

    if (!ctl && !quiet)
        PAL_ERR(LOG_TAG, "no mixer control %s", name.c_str());

    return ctl;
}

int ampSetInt(struct mixer *hw, const char *amp, const char *what, int value) {
    struct mixer_ctl *ctl = ampCtl(hw, amp, what);

    if (!ctl)
        return -ENOENT;

    if (mixer_ctl_set_value(ctl, 0, value)) {
        PAL_ERR(LOG_TAG, "set %s = %d failed", ampCtlName(amp, what).c_str(), value);
        return -EIO;
    }

    return 0;
}

int ampSetEnum(struct mixer *hw, const char *amp, const char *what, const char *value) {
    struct mixer_ctl *ctl = ampCtl(hw, amp, what);

    if (!ctl)
        return -ENOENT;

    if (mixer_ctl_set_enum_by_string(ctl, value)) {
        PAL_ERR(LOG_TAG, "set %s = %s failed", ampCtlName(amp, what).c_str(), value);
        return -EIO;
    }

    return 0;
}

/* A coefficient; all 0xff when it cannot be read. */
int ampGet(struct mixer *hw, const char *amp, const char *what, Be32 *value) {
    struct mixer_ctl *ctl = ampCtl(hw, amp, what);

    memset(value->b, 0xff, sizeof(value->b));

    if (!ctl)
        return -ENOENT;

    if (mixer_ctl_get_array(ctl, value->b, sizeof(value->b))) {
        PAL_ERR(LOG_TAG, "get %s failed", ampCtlName(amp, what).c_str());
        memset(value->b, 0xff, sizeof(value->b));
        return -EIO;
    }

    return 0;
}

int ampSet(struct mixer *hw, const char *amp, const char *what, const Be32 &value) {
    struct mixer_ctl *ctl = ampCtl(hw, amp, what);

    if (!ctl)
        return -ENOENT;

    if (mixer_ctl_set_array(ctl, value.b, sizeof(value.b))) {
        PAL_ERR(LOG_TAG, "set %s failed", ampCtlName(amp, what).c_str());
        return -EIO;
    }

    return 0;
}

/* A CS35L45 boots its DSP with a switch, a CS35L41 with the first stream. */
bool ampIsL45(struct mixer *hw, const char *amp) {
    return ampCtl(hw, amp, kCtlBoot, true) != nullptr;
}

/* Keep an amp that hibernates (CS35L41) awake while its DSP is accessed. */
bool ampWake(struct mixer *hw, const char *amp, bool wake) {
    if (!ampCtl(hw, amp, kCtlForceWake, true))
        return false;

    return !ampSetInt(hw, amp, kCtlForceWake, wake ? 1 : 0);
}

/* ---- silence ---- */

/* Play a buffer of silence on the speaker so that the booted DSPs start. */
void playSilence() {
    std::vector<uint8_t> zeros(kSilenceBufSize, 0);
    struct pal_stream_attributes attr = {};
    struct pal_device dev = {};
    struct pal_buffer buf = {};
    pal_stream_handle_t *handle = nullptr;
    int ret;

    attr.type = PAL_STREAM_LOW_LATENCY;
    attr.direction = PAL_AUDIO_OUTPUT;
    attr.out_media_config.sample_rate = kSilenceRate;
    attr.out_media_config.bit_width = 16;
    attr.out_media_config.aud_fmt_id = PAL_AUDIO_FMT_PCM_S16_LE;
    attr.out_media_config.ch_info.channels = 2;
    attr.out_media_config.ch_info.ch_map[0] = PAL_CHMAP_CHANNEL_FL;
    attr.out_media_config.ch_info.ch_map[1] = PAL_CHMAP_CHANNEL_FR;
    dev.id = PAL_DEVICE_OUT_SPEAKER;
    dev.config = attr.out_media_config;
    strlcpy(dev.custom_config.custom_key, kKeySilence, sizeof(dev.custom_config.custom_key));

    ret = pal_stream_open(&attr, 1, &dev, 0, nullptr, nullptr, 0, &handle);
    if (ret) {
        PAL_ERR(LOG_TAG, "silence stream open failed %d", ret);
        return;
    }

    ret = pal_stream_start(handle);
    if (ret) {
        PAL_ERR(LOG_TAG, "silence stream start failed %d", ret);
    } else {
        buf.buffer = zeros.data();
        buf.size = zeros.size();
        if (pal_stream_write(handle, &buf) < 0)
            PAL_ERR(LOG_TAG, "silence stream write failed");

        pal_stream_stop(handle);
    }

    pal_stream_close(handle);
}

class SonyCirrusCal {
public:
    static SonyCirrusCal &get() {
        static SonyCirrusCal instance;
        return instance;
    }

    void init();
    void deinit();

private:
    bool mixerOpen();
    bool loadFirmware(const char *amp);
    void applyCal(const char *amp, const SpkCal &spk);
    bool boot(const char *amp);
    bool checkCal(const char *amp, const SpkCal &spk);
    bool waitBoot();
    void fwDownload();

    std::mutex mLock;
    std::condition_variable mCond;      /* stop requested */
    bool mStarted = false;
    bool mStop = false;
    std::thread mThread;                /* firmware download */
    int mCard = -1;
    struct mixer *mHw = nullptr;        /* own: lists the firmware's controls */
    /* [SPK_FIRST] "L", [SPK_SECOND] "R" or mono */
    std::vector<SpkCal> mCal = std::vector<SpkCal>(SPK_COUNT);
};

/*
 * (Re)open the mixer of the sound card. tinyalsa lists the controls when the
 * mixer is opened, and the firmware's "DSP1 Protection cd" controls only come
 * with the firmware: reopen it after each download.
 */
bool SonyCirrusCal::mixerOpen() {
    if (mHw)
        mixer_close(mHw);

    mHw = mixer_open(mCard);
    if (!mHw)
        PAL_ERR(LOG_TAG, "cannot open the mixer of card %d", mCard);

    return mHw != nullptr;
}

/* Load the Protection firmware into the DSP of @amp, without booting it. */
bool SonyCirrusCal::loadFirmware(const char *amp) {
    const char *name = amp ? amp : "";
    bool l45 = ampIsL45(mHw, amp);
    Be32 enable;
    bool ok;

    /* not this amp layout (mono vs. L/R) */
    if (!ampCtl(mHw, amp, kCtlPreload, true))
        return false;

    /* on a cold boot it is off, and cannot be set before a firmware download */
    if (l45 && mixer_ctl_get_value(ampCtl(mHw, amp, kCtlBoot), 0) > 0)
        ampSetInt(mHw, amp, kCtlBoot, 0);
    else if (ampCtl(mHw, amp, kCtlDspBooted, true))
        ampSetInt(mHw, amp, kCtlDspBooted, 0);

    ok = !ampSetInt(mHw, amp, kCtlPreload, 0) &&
         !ampSetEnum(mHw, amp, kCtlFirmware, kFwProtection) &&
         !(l45 ? ampSetEnum(mHw, amp, kCtlDacpcmSource, kDacpcmDsp)
               : ampSetEnum(mHw, amp, kCtlPcmSource, kPcmSourceDsp)) &&
         !ampSetInt(mHw, amp, kCtlPreload, 1);
    std::this_thread::sleep_for(std::chrono::milliseconds(kFwSettleMs));
    if (!ok || !mixerOpen())
        return false;

    ampGet(mHw, amp, kCtlCsplEnable, &enable);
    if (be32ToU32(enable) != kCsplEnabled) {
        PAL_ERR(LOG_TAG, "'%s': firmware download failed, CSPL_ENABLE 0x%x", name,
                be32ToU32(enable));
        return false;
    }

    PAL_INFO(LOG_TAG, "'%s': firmware downloaded", name);

    return true;
}

void SonyCirrusCal::applyCal(const char *amp, const SpkCal &spk) {
    const char *name = amp ? amp : "";
    bool wake;

    if (calUnset(spk)) {
        PAL_ERR(LOG_TAG, "'%s': no calibration (R %d status %d checksum %d)", name,
                !be32Unset(spk.r), !be32Unset(spk.status), !be32Unset(spk.checksum));
        return;
    }

    wake = ampWake(mHw, amp, true);
    ampSet(mHw, amp, kCtlCalR, spk.r);
    ampSet(mHw, amp, kCtlCalStatus, spk.status);
    ampSet(mHw, amp, kCtlCalChecksum, spk.checksum);
    if (wake)
        ampWake(mHw, amp, false);

    PAL_INFO(LOG_TAG, "'%s': calibration written, R 0x%x status 0x%x checksum 0x%x",
             name, be32ToU32(spk.r), be32ToU32(spk.status), be32ToU32(spk.checksum));
}

/* Boot the DSP of a CS35L45; a CS35L41 boots with the silence stream. */
bool SonyCirrusCal::boot(const char *amp) {
    return ampIsL45(mHw, amp) ? !ampSetInt(mHw, amp, kCtlBoot, 1) : true;
}

/*
 * Whether the booted DSP of @amp runs with the calibration. A CS35L41 is not
 * checked: its result is only reported.
 */
bool SonyCirrusCal::checkCal(const char *amp, const SpkCal &spk) {
    const char *name = amp ? amp : "";
    bool l41 = !ampIsL45(mHw, amp);
    Be32 setStatus, r, rSelected, state;
    bool wake, ok;

    wake = l41 && ampWake(mHw, amp, true);
    ampGet(mHw, amp, kCtlCalSetStatus, &setStatus);
    ampGet(mHw, amp, kCtlCalR, &r);
    ampGet(mHw, amp, kCtlCalRSelected, &rSelected);
    ampGet(mHw, amp, kCtlCsplState, &state);
    if (wake)
        ampWake(mHw, amp, false);

    if (be32Unset(spk.r)) {
        PAL_INFO(LOG_TAG, "'%s': booted without calibration, CSPL_STATE 0x%x", name,
                 be32ToU32(state));
        return l41 || be32ToU32(state) == kCsplStateRunning;
    }

    ok = be32ToU32(setStatus) == kCalSetStatusApplied &&
         be32ToU32(state) == kCsplStateRunning &&
         !memcmp(rSelected.b, spk.r.b, sizeof(rSelected.b));
    if (ok) {
        PAL_INFO(LOG_TAG, "'%s': calibration applied, R 0x%x", name,
                 be32ToU32(rSelected));
    } else {
        PAL_ERR(LOG_TAG, "'%s': calibration not applied, CAL_SET_STATUS 0x%x "
                "CAL_R 0x%x CAL_R_SELECTED 0x%x CSPL_STATE 0x%x", name,
                be32ToU32(setStatus), be32ToU32(r), be32ToU32(rSelected),
                be32ToU32(state));
    }

    return ok || l41;
}

/*
 * Wait for the boot to complete, unless PAL is going down; false if it is.
 * pal_init is too early for the download: the ADSP does not open the
 * speaker graph that early on every device, and without the silence stream
 * a CS35L45 never starts with its calibration.
 */
bool SonyCirrusCal::waitBoot() {
    std::vector<char> value(PROPERTY_VALUE_MAX, 0);
    std::unique_lock<std::mutex> lock(mLock);
    bool logged = false;

    for (;;) {
        property_get("sys.boot_completed", value.data(), "0");
        if (!strcmp(value.data(), "1"))
            return true;

        if (!logged) {
            PAL_INFO(LOG_TAG, "waiting for the boot to complete");
            logged = true;
        }

        if (mCond.wait_for(lock, std::chrono::milliseconds(kBootPollMs), [this] { return mStop; }))
            return false;
    }
}

/* Download the Protection firmware with the TA calibration. */
void SonyCirrusCal::fwDownload() {
    if (!waitBoot())
        return;

    bool mono = false, left = false, right = false;

    if (loadFirmware(nullptr)) {
        applyCal(nullptr, mCal[SPK_SECOND]);
        if (boot(nullptr)) {
            playSilence();
            mono = checkCal(nullptr, mCal[SPK_SECOND]);
        }
    }

    if (loadFirmware("L")) {
        applyCal("L", mCal[SPK_FIRST]);
        left = boot("L");
        if (loadFirmware("R")) {
            applyCal("R", mCal[SPK_SECOND]);
            right = boot("R");
        }

        if (left && right) {
            playSilence();
            left = checkCal("L", mCal[SPK_FIRST]);
            right = checkCal("R", mCal[SPK_SECOND]);
        } else {
            left = right = false;
        }
    }

    PAL_INFO(LOG_TAG, "firmware download done: mono %d L %d R %d", mono, left, right);
}

void SonyCirrusCal::init() {
    std::shared_ptr<ResourceManager> rm = ResourceManager::getInstance();
    std::lock_guard<std::mutex> lock(mLock);

    if (mStarted || !rm)
        return;

    mCard = rm->getHwSndCard();
    if (!mixerOpen())
        return;

    if (!ampCtl(mHw, nullptr, kCtlPreload, true) && !ampCtl(mHw, "L", kCtlPreload, true)) {
        PAL_DBG(LOG_TAG, "no Cirrus DSP on this sound card");
        mixer_close(mHw);
        mHw = nullptr;
        return;
    }

    if (!readTaCal(&mCal))
        PAL_INFO(LOG_TAG, "no TA access, booting the firmware uncalibrated");

    mStarted = true;
    mStop = false;
    mThread = std::thread(&SonyCirrusCal::fwDownload, this);
}

void SonyCirrusCal::deinit() {
    {
        std::lock_guard<std::mutex> lock(mLock);
        mStop = true;
    }

    mCond.notify_all();
    if (mThread.joinable())
        mThread.join();

    std::lock_guard<std::mutex> lock(mLock);
    if (mHw) {
        mixer_close(mHw);
        mHw = nullptr;
    }

    mStarted = false;
}

} /* namespace */

void sonyCirrusCalInit(void) {
    SonyCirrusCal::get().init();
}

void sonyCirrusCalDeinit(void) {
    SonyCirrusCal::get().deinit();
}
