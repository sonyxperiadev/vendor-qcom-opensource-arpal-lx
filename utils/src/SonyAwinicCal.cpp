/* SPDX-License-Identifier: BSD-3-Clause-Clear
 * Copyright (C) 2026 Pavel Dubrova <pashadubrova@gmail.com>
 *
 * Sony speaker calibration for Awinic smart PAs (AW882xx).
 *
 * The Awinic speaker protection algorithm runs as a module in the speaker
 * graph (module id 0x10013D01, tagged MODULE_SP) and needs the speaker DC
 * resistance (Re) measured at the factory. The PA kernel driver cannot
 * reach the DSP, so PAL has to:
 *  - send the factory speaker DC resistance (Re) to the module whenever a
 *    session starts on the speaker,
 *  - send the PA voltage offsets the driver reports,
 *  - relay the algorithm authentication handshake between the module and
 *    the PAs (DSP challenge -> "aw_algo_auth" control -> DSP), for module
 *    builds that ask for it,
 *  - measure Re (factory calibration) and store it when no calibration is
 *    stored. The measurement runs on silence played by PAL itself, once the
 *    speaker is free after boot.
 *
 * Calibration file: /mnt/vendor/persist/factory/audio/aw_cali.bin, one
 * "%10d" field per PA channel, Re in mOhm.
 *
 * Module parameters are reached through the "<pcm> setParam/getParam" FE
 * controls. Channel commands are wrapped in messages: PA channels 0-3 use
 * one of four per-pair "message" params with a short header, channels 4-7
 * (and the voltage offset on every channel) use a versioned, checksummed
 * message param.
 *
 * Built with the soong config variable pal.awinic_cal. Everything is a
 * no-op when the sound card has no Awinic PA controls ("aw_dev_<n>_monitor").
 */

#define LOG_TAG "PAL: SonyAwinicCal"

#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <cutils/properties.h>
#include <fcntl.h>
#include <unistd.h>

#include "Device.h"
#include "PalApi.h"
#include "ResourceManager.h"
#include "Session.h"
#include "SessionAlsaUtils.h"
#include "SonyAwinicCal.h"
#include "Stream.h"
#include "apm_api.h"

namespace {

constexpr char kCaliFile[] = "/mnt/vendor/persist/factory/audio/aw_cali.bin";
constexpr char kSmartPaNode[] = "/dev/aw882xx_smartpa";
constexpr char kAutoAttemptsFile[] = "/data/vendor/audio/awinic_cali_attempts";

constexpr int kFieldLen = 10;           /* one "%10d" field per channel */
constexpr int kChMax = 8;
constexpr int kReSaneMin = 1000;        /* mOhm, used without driver range */
constexpr int kReSaneMax = 40000;
constexpr size_t kTagInfoSize = 1024;   /* as filled by getTagsWithModuleInfo() */

/* calibration timing, as the Awinic tool does it */
constexpr int kCaliSettleMs = 3000;
constexpr int kCaliReads = 8;
constexpr int kCaliReadGapMs = 32;
constexpr int kCaliMaxSpreadPct = 2;    /* two measurements must agree */

/* automatic calibration when none is stored */
constexpr int kAutoMaxAttempts = 3;     /* over all boots */
constexpr int kAutoPollMs = 2000;       /* boot completion poll */
constexpr int kAutoSettleMs = 10000;    /* after boot completion */
constexpr int kAutoBusyRetryMs = 30000; /* while the speaker is in use */

/* silence played when nothing else runs the speaker graph */
constexpr uint32_t kSilenceRate = 48000;
constexpr size_t kSilenceBufSize = 3840; /* 20 ms, 48 kHz 16 bit stereo */

/*
 * The param and message ids, the message layouts and the Re format below
 * are those of the Awinic PA kernel driver, aw882xx_dsp.c and aw882xx_dsp.h
 * (techpack/audio/asoc/codecs/aw882xx), which sends them to the DSP on
 * platforms where it can. The module id and the Re array param are those
 * of the Awinic module in the speaker graph.
 */
constexpr uint32_t kAlgoModuleId = 0x10013D01;

/* module params */
constexpr uint32_t kParamReArray = 0x10013D32;
constexpr uint32_t kParamMsgV1 = 0x10013D37;
constexpr uint32_t kParamAuth = 0x10013D46;
constexpr uint32_t kParamMsg[] = { 0x10013D2A, 0x10013D2B, 0x10013D36, 0x10013D33 };

/* message ids */
constexpr uint32_t kMsgCaliEn = 0x01;
constexpr uint32_t kMsgHmute = 0x02;
constexpr uint32_t kMsgVoltageOffset = 0x1F;
constexpr uint32_t kMsgRealDataL = 0x10013D21;
constexpr uint32_t kMsgRealDataR = 0x10013D22;

constexpr int32_t kCaliModeOff = 0;
constexpr int32_t kCaliModeRe = 1;
constexpr int kNoOffset = 0xffff;       /* driver: PA needs no offset */

/* short message (channels 0-3) */
enum { MSG_TYPE_DATA = 0, MSG_TYPE_CMD = 1 };
struct MsgHdr {
    int32_t type;
    int32_t opcode;
    int32_t version;                    /* 1 */
    int32_t reserved[3];
};

/* versioned message */
enum { MSG_V1_WRITE_CMD = 0, MSG_V1_WRITE_DATA = 1, MSG_V1_READ_DATA = 2 };
constexpr int32_t kMsgV1Version = 0x10000000;
struct MsgHdrV1 {
    int32_t checksum;                   /* byte sum of everything after it */
    int32_t version;
    int32_t type;
    int32_t paramId;
    int32_t channel;
    int32_t num;
    int32_t dataSize;
    int32_t reserved[3];
};

struct ReEntry {
    int32_t channel;
    int32_t re;                         /* DSP format, Q12 Ohm */
};

struct AuthData {
    int32_t mode;
    int32_t regCrc;
    int32_t random;
    int32_t chipId;
    int32_t checkResult;
};

int32_t reToDsp(int re) {
    return (int32_t)(((int64_t)re << 12) / 1000);
}

int reFromDsp(int32_t re) {
    return (int)(((int64_t)re * 1000) >> 12);
}

size_t align4(size_t x) {
    return (x + 3) & ~(size_t)3;
}

size_t align8(size_t x) {
    return (x + 7) & ~(size_t)7;
}

/* The speaker graph of one FE: where the Awinic module can be reached. */
struct Path {
    struct mixer *mixer;                /* virtual mixer */
    int device;                         /* FE pcm/compress device id */
    std::string intf;                   /* speaker backend */
    uint32_t miid;
};

std::mutex gDspLock;                    /* keeps message exchanges atomic */

uint32_t findMiid(struct mixer *mixer, int device, const char *intf) {
    std::vector<uint8_t> tagInfo(kTagInfoSize, 0);
    struct gsl_tag_module_info *tags = (struct gsl_tag_module_info *)tagInfo.data();
    struct gsl_tag_module_info_entry *entry;
    size_t offset;

    if (SessionAlsaUtils::getTagsWithModuleInfo(mixer, device, intf, tagInfo.data()))
        return 0;

    offset = offsetof(struct gsl_tag_module_info, tag_module_entry);
    for (uint32_t i = 0; i < tags->num_tags; i++) {
        if (offset + sizeof(*entry) > tagInfo.size())
            break;

        entry = (struct gsl_tag_module_info_entry *)(tagInfo.data() + offset);
        offset += sizeof(*entry) +
                  entry->num_modules * sizeof(struct gsl_module_id_info_entry);
        if (offset > tagInfo.size())
            break;

        if (entry->tag_id == MODULE_SP && entry->num_modules &&
            entry->module_entry[0].module_id == kAlgoModuleId)
            return entry->module_entry[0].module_iid;
    }

    return 0;
}

/* ---- module params ---- */

int dspSetParam(const Path &p, uint32_t paramId, const void *data, size_t size) {
    size_t body = align4(size);
    std::vector<uint8_t> buf(align8(sizeof(struct apm_module_param_data_t) + body), 0);
    struct apm_module_param_data_t *hdr = (struct apm_module_param_data_t *)buf.data();

    hdr->module_instance_id = p.miid;
    hdr->param_id = paramId;
    hdr->param_size = body;
    memcpy(buf.data() + sizeof(*hdr), data, size);

    if (SessionAlsaUtils::setMixerParameter(p.mixer, p.device, buf.data(), buf.size())) {
        PAL_ERR(LOG_TAG, "set param 0x%x failed", paramId);
        return -EIO;
    }

    return 0;
}

int dspGetParam(const Path &p, uint32_t paramId, void *data, size_t size,
                bool optional = false) {
    std::shared_ptr<ResourceManager> rm = ResourceManager::getInstance();
    std::vector<uint8_t> buf(align8(sizeof(struct apm_module_param_data_t) + size), 0);
    struct apm_module_param_data_t *hdr = (struct apm_module_param_data_t *)buf.data();
    const char *pcmName = rm->getDeviceNameFromID(p.device);
    struct mixer_ctl *ctl;
    std::string name;

    if (!pcmName)
        return -EINVAL;

    name = std::string(pcmName) + " getParam";
    ctl = mixer_get_ctl_by_name(p.mixer, name.c_str());
    if (!ctl) {
        PAL_ERR(LOG_TAG, "no mixer control %s", name.c_str());
        return -ENOENT;
    }

    hdr->module_instance_id = p.miid;
    hdr->param_id = paramId;
    hdr->param_size = buf.size() - sizeof(*hdr);

    if (mixer_ctl_set_array(ctl, buf.data(), buf.size()) ||
        mixer_ctl_get_array(ctl, buf.data(), buf.size())) {
        if (optional) {
            PAL_DBG(LOG_TAG, "get param 0x%x failed", paramId);
        } else {
            PAL_ERR(LOG_TAG, "get param 0x%x failed", paramId);
        }
        return -EIO;
    }

    memcpy(data, buf.data() + sizeof(*hdr), size);

    return 0;
}

/* ---- channel messages ---- */

int32_t checksum(const std::vector<uint8_t> &msg) {
    int32_t sum = 0;

    for (size_t i = sizeof(int32_t); i < msg.size(); i++)
        sum += msg[i];

    return sum;
}

std::vector<uint8_t> makeMsgV1(int type, int ch, uint32_t msgId,
                               const void *data, size_t size) {
    std::vector<uint8_t> msg(sizeof(MsgHdrV1) + (data ? size : 0), 0);
    MsgHdrV1 *hdr = (MsgHdrV1 *)msg.data();

    hdr->version = kMsgV1Version;
    hdr->type = type;
    hdr->paramId = msgId;
    hdr->channel = ch;
    hdr->num = 1;
    hdr->dataSize = size;               /* a command announces the size it wants */

    if (data)
        memcpy(msg.data() + sizeof(*hdr), data, size);

    hdr->checksum = checksum(msg);

    return msg;
}

int writeMsg(const Path &p, int ch, uint32_t msgId, const void *data, size_t size,
             bool forceV1 = false) {
    std::lock_guard<std::mutex> lock(gDspLock);

    if (ch < 4 && !forceV1) {
        std::vector<uint8_t> msg(sizeof(MsgHdr) + size, 0);
        MsgHdr *hdr = (MsgHdr *)msg.data();

        hdr->type = MSG_TYPE_DATA;
        hdr->opcode = msgId;
        hdr->version = 1;
        memcpy(msg.data() + sizeof(*hdr), data, size);

        return dspSetParam(p, kParamMsg[ch / 2], msg.data(), msg.size());
    }

    std::vector<uint8_t> msg = makeMsgV1(MSG_V1_WRITE_DATA, ch, msgId, data, size);

    return dspSetParam(p, kParamMsgV1, msg.data(), msg.size());
}

int readMsg(const Path &p, int ch, uint32_t msgId, void *data, size_t size) {
    std::lock_guard<std::mutex> lock(gDspLock);
    int ret;

    if (ch < 4) {
        MsgHdr cmd = {};

        cmd.type = MSG_TYPE_CMD;
        cmd.opcode = msgId;
        cmd.version = 1;
        ret = dspSetParam(p, kParamMsg[ch / 2], &cmd, sizeof(cmd));
        if (!ret)
            ret = dspGetParam(p, kParamMsg[ch / 2], data, size);

        return ret;
    }

    std::vector<uint8_t> cmd = makeMsgV1(MSG_V1_WRITE_CMD, ch, msgId, nullptr, size);
    ret = dspSetParam(p, kParamMsgV1, cmd.data(), cmd.size());
    if (ret)
        return ret;

    std::vector<uint8_t> reply(sizeof(MsgHdrV1) + size, 0);
    ret = dspGetParam(p, kParamMsgV1, reply.data(), reply.size());
    if (ret)
        return ret;

    MsgHdrV1 *hdr = (MsgHdrV1 *)reply.data();
    if (hdr->type != MSG_V1_READ_DATA || hdr->checksum != checksum(reply)) {
        PAL_ERR(LOG_TAG, "bad reply to msg 0x%x on ch%d", msgId, ch);
        return -EIO;
    }

    memcpy(data, reply.data() + sizeof(*hdr), size);

    return 0;
}

int writeMsgInt(const Path &p, int ch, uint32_t msgId, int32_t value) {
    return writeMsg(p, ch, msgId, &value, sizeof(value));
}

/* ---- PA driver (hw mixer controls and the misc node) ---- */

/* per-PA control "aw_dev_<ch>_<what>" */
struct mixer_ctl *paCtl(struct mixer *hw, const char *what, int ch) {
    std::string name = "aw_dev_" + std::to_string(ch) + "_" + what;

    return mixer_get_ctl_by_name(hw, name.c_str());
}

/* The driver creates one "aw_dev_<n>_monitor" control per PA. */
int paCount(struct mixer *hw) {
    int n = 0;

    while (n < kChMax && paCtl(hw, "monitor", n))
        n++;

    return n;
}

int paGet(struct mixer *hw, const char *what, int ch, int *value) {
    struct mixer_ctl *ctl = paCtl(hw, what, ch);

    if (!ctl)
        return -ENOENT;

    *value = mixer_ctl_get_value(ctl, 0);

    return 0;
}

int paSet(struct mixer *hw, const char *what, int ch, int value) {
    struct mixer_ctl *ctl = paCtl(hw, what, ch);

    if (!ctl)
        return -ENOENT;

    return mixer_ctl_set_value(ctl, 0, value);
}

/* Allowed Re per channel from the driver: "<ch>:re_min:<n> re_max:<n> ..." */
bool paReRange(int count, std::vector<int> *reMin, std::vector<int> *reMax) {
    static const char cmd[] = "get_re_range";
    std::vector<char> buf(256, 0);
    const char *pos = buf.data();
    ssize_t len;
    int fd;

    fd = open(kSmartPaNode, O_WRONLY | O_CLOEXEC);
    if (fd < 0)
        return false;

    len = write(fd, cmd, sizeof(cmd));
    close(fd);
    if (len != (ssize_t)sizeof(cmd))
        return false;

    fd = open(kSmartPaNode, O_RDONLY | O_CLOEXEC);
    if (fd < 0)
        return false;

    len = read(fd, buf.data(), buf.size() - 1);
    close(fd);
    if (len <= 0)
        return false;

    reMin->assign(count, 0);
    reMax->assign(count, 0);
    for (int ch = 0; ch < count; ch++) {
        pos = strstr(pos, "re_min:");
        if (!pos || sscanf(pos, "re_min:%d re_max:%d", &(*reMin)[ch], &(*reMax)[ch]) != 2)
            return false;

        pos++;
    }

    return true;
}

/* ---- calibration files ---- */

/* Re in mOhm per channel, 0 where the field is missing or not sane */
std::vector<int> loadReFile() {
    std::vector<char> buf(kFieldLen * kChMax + 1, 0);
    std::vector<int> re;
    ssize_t len;
    int fd;

    fd = open(kCaliFile, O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        PAL_INFO(LOG_TAG, "no calibration file: %s", strerror(errno));
        return re;
    }

    len = read(fd, buf.data(), buf.size() - 1);
    close(fd);

    for (int ch = 0; len > 0 && (ch + 1) * kFieldLen <= len; ch++) {
        std::string field(buf.data() + ch * kFieldLen, kFieldLen);
        char *end;
        long value;

        errno = 0;
        value = strtol(field.c_str(), &end, 10);
        if (end == field.c_str() || errno || value < kReSaneMin || value > kReSaneMax) {
            PAL_ERR(LOG_TAG, "ch%d: invalid Re '%s'", ch, field.c_str());
            value = 0;
        }

        re.push_back((int)value);
    }

    return re;
}

bool writeFile(const char *path, const std::string &data) {
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    bool ok;

    if (fd < 0) {
        PAL_ERR(LOG_TAG, "cannot open %s: %s", path, strerror(errno));
        return false;
    }

    ok = write(fd, data.data(), data.size()) == (ssize_t)data.size() && !fsync(fd);
    close(fd);
    if (!ok)
        PAL_ERR(LOG_TAG, "cannot write %s", path);

    return ok;
}

bool saveRe(const std::vector<int> &re) {
    std::vector<char> field(32);
    std::string bin;

    for (int value : re) {
        snprintf(field.data(), field.size(), "%10d", value);
        bin += field.data();
    }

    return writeFile(kCaliFile, bin);
}

/* ---- the speaker graph, for calibration ---- */

std::vector<Stream *> speakerStreams() {
    std::shared_ptr<ResourceManager> rm = ResourceManager::getInstance();
    std::vector<Stream *> streams;
    std::shared_ptr<Device> dev;
    struct pal_device dattr = {};

    dattr.id = PAL_DEVICE_OUT_SPEAKER;
    dev = Device::getInstance(&dattr, rm);
    if (dev)
        rm->getActiveStream(streams, dev);

    return streams;
}

bool findSpeakerPath(Path *p) {
    std::shared_ptr<ResourceManager> rm = ResourceManager::getInstance();
    std::vector<Stream *> streams = speakerStreams();
    struct mixer *mixer = nullptr;
    std::string backend;

    if (streams.empty() || rm->getBackendName(PAL_DEVICE_OUT_SPEAKER, backend) ||
        rm->getVirtualAudioMixer(&mixer))
        return false;

    for (Stream *s : streams) {
        Session *session = nullptr;
        int device = -1;

        if (s->getAssociatedSession(&session) || !session ||
            !session->getFEMixerCtl("getParam", &device, PAL_AUDIO_OUTPUT) || device < 0)
            continue;
        p->miid = findMiid(mixer, device, backend.c_str());
        if (p->miid) {
            p->mixer = mixer;
            p->device = device;
            p->intf = backend;

            return true;
        }
    }

    return false;
}

/*
 * Silence on the speaker for as long as it lives, so that the speaker graph
 * and the Awinic module run while nothing else plays.
 */
class SilenceStream {
public:
    ~SilenceStream() { stop(); }
    bool start();
    void stop();

private:
    void writer();

    pal_stream_handle_t *mHandle = nullptr;
    std::thread mWriter;
    std::atomic<bool> mRun{false};
};

bool SilenceStream::start() {
    struct pal_stream_attributes attr = {};
    struct pal_device dev = {};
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

    ret = pal_stream_open(&attr, 1, &dev, 0, nullptr, nullptr, 0, &mHandle);
    if (ret) {
        PAL_ERR(LOG_TAG, "silence stream open failed %d", ret);
        mHandle = nullptr;
        return false;
    }

    ret = pal_stream_start(mHandle);
    if (ret) {
        PAL_ERR(LOG_TAG, "silence stream start failed %d", ret);
        pal_stream_close(mHandle);
        mHandle = nullptr;
        return false;
    }

    mRun = true;
    mWriter = std::thread(&SilenceStream::writer, this);

    return true;
}

void SilenceStream::writer() {
    std::vector<uint8_t> zeros(kSilenceBufSize, 0);
    struct pal_buffer buf = {};

    while (mRun) {
        buf.buffer = zeros.data();
        buf.size = zeros.size();
        if (pal_stream_write(mHandle, &buf) < 0) {
            PAL_ERR(LOG_TAG, "silence stream write failed");
            break;
        }
    }
}

void SilenceStream::stop() {
    if (!mHandle)
        return;

    mRun = false;
    if (mWriter.joinable())
        mWriter.join();

    pal_stream_stop(mHandle);
    pal_stream_close(mHandle);
    mHandle = nullptr;
}

/* automatic calibration attempts, kept across boots */
int autoAttempts() {
    FILE *fp = fopen(kAutoAttemptsFile, "re");
    int n = 0;

    if (fp) {
        if (fscanf(fp, "%d", &n) != 1)
            n = 0;

        fclose(fp);
    }

    return n;
}

class SonyAwinicCal {
public:
    static SonyAwinicCal &get() {
        static SonyAwinicCal instance;
        return instance;
    }

    void init();
    void deinit();
    void prepareSession(struct mixer *mixer, int device, const char *intf);
    void viFeedbackStarted();

private:
    std::vector<int> calibratedRe();
    void sendRe(const Path &p, const std::vector<int> &re);
    void sendOffsets(const Path &p, struct mixer *hw);
    void authenticate(const Path &p, struct mixer *hw);
    int runCalibration();
    void autoCalibration();
    bool waitStop(int ms);
    int measureOnce(const Path &p, struct mixer *hw, int count, std::vector<int> *re);
    int measureRe(const Path &p, struct mixer *hw, std::vector<int> *re);

    std::atomic<bool> mPresent{false};  /* the sound card has Awinic PAs */
    std::mutex mLock;
    std::condition_variable mCond;      /* stop requested */
    bool mLoaded = false;
    std::vector<int> mRe;               /* mOhm per channel, 0 = unknown */
    bool mStop = false;
    std::thread mAutoThread;            /* calibration when the file is missing */
};

std::vector<int> SonyAwinicCal::calibratedRe() {
    std::lock_guard<std::mutex> lock(mLock);

    if (!mLoaded) {
        mRe = loadReFile();
        mLoaded = true;
    }

    return mRe;
}

void SonyAwinicCal::sendRe(const Path &p, const std::vector<int> &re) {
    std::vector<ReEntry> entries;

    for (size_t ch = 0; ch < re.size(); ch++)
        if (re[ch])
            entries.push_back({ (int32_t)ch, reToDsp(re[ch]) });

    if (entries.empty())
        return;

    if (!dspSetParam(p, kParamReArray, entries.data(), entries.size() * sizeof(ReEntry)))
        PAL_INFO(LOG_TAG, "Re set for %zu channel(s), miid 0x%x", entries.size(), p.miid);
}

void SonyAwinicCal::sendOffsets(const Path &p, struct mixer *hw) {
    int count = paCount(hw);

    for (int ch = 0; ch < count; ch++) {
        int offset;

        if (paGet(hw, "offset", ch, &offset) || offset == kNoOffset)
            continue;

        if (!writeMsg(p, ch, kMsgVoltageOffset, &offset, sizeof(offset), true))
            PAL_DBG(LOG_TAG, "ch%d: voltage offset %d", ch, offset);
    }
}

/*
 * The module hands out a challenge, the PA driver answers it. Optional: not
 * every module build authenticates, and one that does not rejects the
 * authentication param.
 */
void SonyAwinicCal::authenticate(const Path &p, struct mixer *hw) {
    struct mixer_ctl *ctl = mixer_get_ctl_by_name(hw, "aw_algo_auth");
    AuthData auth = {};

    if (!ctl) {
        PAL_DBG(LOG_TAG, "no aw_algo_auth control, skipping authentication");
        return;
    }

    std::lock_guard<std::mutex> lock(gDspLock);
    if (dspGetParam(p, kParamAuth, &auth, sizeof(auth), true)) {
        PAL_DBG(LOG_TAG, "module does not authenticate, skipping");
        return;
    }

    if (mixer_ctl_set_array(ctl, &auth, sizeof(auth)) ||
        mixer_ctl_get_array(ctl, &auth, sizeof(auth)) ||
        dspSetParam(p, kParamAuth, &auth, sizeof(auth))) {
        PAL_ERR(LOG_TAG, "algorithm authentication failed");
        return;
    }

    PAL_DBG(LOG_TAG, "algorithm authenticated, mode %d", auth.mode);
}

void SonyAwinicCal::prepareSession(struct mixer *mixer, int device, const char *intf) {
    std::shared_ptr<ResourceManager> rm = ResourceManager::getInstance();
    struct mixer *hw = nullptr;
    Path p = { mixer, device, intf, 0 };

    if (!mPresent)
        return;

    p.miid = findMiid(mixer, device, intf);
    if (!p.miid) {
        PAL_DBG(LOG_TAG, "Awinic module not found on %s", intf);
        return;
    }

    sendRe(p, calibratedRe());
    if (rm->getHwAudioMixer(&hw) || !hw)
        return;

    sendOffsets(p, hw);
    authenticate(p, hw);
}

/*
 * One Re measurement: with the PAs feeding back I/V and the driver's own
 * monitor paused, the module is muted and switched to Re calibration; after
 * it has settled, its real-time Re is averaged over a few reads.
 */
int SonyAwinicCal::measureOnce(const Path &p, struct mixer *hw, int count, std::vector<int> *re) {
    std::vector<int> monitor(count, -1);
    int ret = 0;

    for (int ch = 0; ch < count && !ret; ch++) {
        paSet(hw, "iv_output", ch, 1);
        if (!paGet(hw, "monitor", ch, &monitor[ch]))
            paSet(hw, "monitor", ch, 0);

        ret = writeMsgInt(p, ch, kMsgHmute, 1);
        if (!ret)
            ret = writeMsgInt(p, ch, kMsgCaliEn, kCaliModeRe);
    }

    if (!ret)
        std::this_thread::sleep_for(std::chrono::milliseconds(kCaliSettleMs));

    re->assign(count, 0);
    for (int ch = 0; ch < count && !ret; ch++) {
        int64_t sum = 0;

        for (int i = 0; i < kCaliReads && !ret; i++) {
            std::vector<int32_t> data(6, 0);    /* [0] is the real-time Re */

            ret = readMsg(p, ch, (ch % 2) ? kMsgRealDataR : kMsgRealDataL,
                          data.data(), data.size() * sizeof(int32_t));
            /* a module without I/V feedback reports -1.0 Ohm */
            if (!ret && data[0] <= 0) {
                PAL_ERR(LOG_TAG, "ch%d: no Re from the module (raw %d), "
                        "is the VI feedback path running?", ch, data[0]);
                ret = -ENODATA;
            }

            sum += reFromDsp(data[0]);
            std::this_thread::sleep_for(std::chrono::milliseconds(kCaliReadGapMs));
        }

        (*re)[ch] = (int)(sum / kCaliReads);
    }

    for (int ch = 0; ch < count; ch++) {
        writeMsgInt(p, ch, kMsgCaliEn, kCaliModeOff);
        writeMsgInt(p, ch, kMsgHmute, 0);
        if (monitor[ch] >= 0)
            paSet(hw, "monitor", ch, monitor[ch]);

        paSet(hw, "iv_output", ch, 0);
    }

    if (ret)
        PAL_ERR(LOG_TAG, "Re measurement failed, ret %d", ret);

    return ret;
}

/* Two measurements that agree, within the driver's range. */
int SonyAwinicCal::measureRe(const Path &p, struct mixer *hw, std::vector<int> *re) {
    int count = paCount(hw);
    std::vector<int> first, second, reMin, reMax;
    int ret;

    if (!count) {
        PAL_ERR(LOG_TAG, "no Awinic PA controls");
        return -ENODEV;
    }

    if (!paReRange(count, &reMin, &reMax)) {
        PAL_ERR(LOG_TAG, "no Re range from %s, using %d-%d mOhm",
                kSmartPaNode, kReSaneMin, kReSaneMax);
        reMin.assign(count, kReSaneMin);
        reMax.assign(count, kReSaneMax);
    }

    ret = measureOnce(p, hw, count, &first);
    if (!ret)
        ret = measureOnce(p, hw, count, &second);

    if (ret)
        return ret;

    re->assign(count, 0);
    for (int ch = 0; ch < count; ch++) {
        int diff = abs(first[ch] - second[ch]);

        (*re)[ch] = (first[ch] + second[ch]) / 2;
        PAL_INFO(LOG_TAG, "ch%d: Re %d mOhm (%d, %d; allowed %d-%d)", ch, (*re)[ch],
                 first[ch], second[ch], reMin[ch], reMax[ch]);
        if ((int64_t)diff * 100 > (int64_t)(*re)[ch] * kCaliMaxSpreadPct) {
            PAL_ERR(LOG_TAG, "ch%d: measurements disagree", ch);
            ret = -EAGAIN;
        } else if ((*re)[ch] < reMin[ch] || (*re)[ch] > reMax[ch]) {
            PAL_ERR(LOG_TAG, "ch%d: Re out of range", ch);
            ret = -ERANGE;
        }
    }

    return ret;
}

/*
 * Measure, store and apply Re. Runs on the speaker stream that is playing,
 * or on silence of its own when nothing is.
 */
int SonyAwinicCal::runCalibration() {
    std::shared_ptr<ResourceManager> rm = ResourceManager::getInstance();
    struct mixer *hw = nullptr;
    SilenceStream silence;
    std::vector<int> re;
    Path p = {};
    int ret;

    if (!findSpeakerPath(&p) && (!silence.start() || !findSpeakerPath(&p))) {
        PAL_ERR(LOG_TAG, "Awinic module not reachable on the speaker");
        ret = -ENODEV;
    } else if (rm->getHwAudioMixer(&hw) || !hw) {
        ret = -ENODEV;
    } else {
        ret = measureRe(p, hw, &re);
        /* a failed measurement never replaces the stored calibration */
        if (!ret && !saveRe(re))
            ret = -EIO;

        if (!ret)
            sendRe(p, re);
    }

    silence.stop();

    std::lock_guard<std::mutex> lock(mLock);
    if (!ret) {
        mRe = re;
        mLoaded = true;
    }

    PAL_INFO(LOG_TAG, "calibration %s, ret %d", ret ? "failed" : "done", ret);

    return ret;
}

/* Sleep, unless PAL is going down; true if it is. */
bool SonyAwinicCal::waitStop(int ms) {
    std::unique_lock<std::mutex> lock(mLock);

    return mCond.wait_for(lock, std::chrono::milliseconds(ms), [this] { return mStop; });
}

/*
 * No stored calibration: measure once the device has booted and the speaker
 * is free, so that it is cold and nothing else plays. A few attempts over
 * all boots, as a speaker that fails every time is likely broken.
 */
void SonyAwinicCal::autoCalibration() {
    int attempts = autoAttempts();
    std::vector<char> value(PROPERTY_VALUE_MAX, 0);
    int ret;
    std::string count;

    if (attempts >= kAutoMaxAttempts) {
        PAL_ERR(LOG_TAG, "no calibration and %d attempts failed, not trying again",
                attempts);
        return;
    }

    for (;;) {
        property_get("sys.boot_completed", value.data(), "0");
        if (!strcmp(value.data(), "1"))
            break;

        if (waitStop(kAutoPollMs))
            return;
    }

    if (waitStop(kAutoSettleMs))
        return;

    for (;;) {
        if (speakerStreams().empty())
            break;

        if (waitStop(kAutoBusyRetryMs))
            return;
    }

    PAL_INFO(LOG_TAG, "no calibration, measuring (attempt %d of %d)",
             attempts + 1, kAutoMaxAttempts);
    /* counted before trying, so that a crash counts too */
    count = std::to_string(attempts + 1);
    writeFile(kAutoAttemptsFile, count);
    /*
     * No speaker graph or no I/V feedback is a setup problem, not a speaker
     * one: do not count it, try again next boot.
     */
    ret = runCalibration();
    if (ret == -ENODEV || ret == -ENODATA)
        writeFile(kAutoAttemptsFile, std::to_string(attempts));
}

/*
 * The VI feedback path has started on the speaker: send Re, offsets and the
 * authentication again, now that the module gets I/V from the PAs. The
 * caller is the VI setup thread, which PAL may join with the resource
 * manager lock held, so this runs on a thread of its own that nothing
 * waits for.
 */
void SonyAwinicCal::viFeedbackStarted() {
    if (!mPresent)
        return;

    std::thread([this] {
        Path p = {};

        if (findSpeakerPath(&p))
            prepareSession(p.mixer, p.device, p.intf.c_str());
        else
            PAL_DBG(LOG_TAG, "VI feedback started, no Awinic module on the speaker");
    }).detach();
}

void SonyAwinicCal::init() {
    std::shared_ptr<ResourceManager> rm = ResourceManager::getInstance();
    struct mixer *hw = nullptr;
    std::vector<int> re;
    int count, valid = 0;

    if (!rm || rm->getHwAudioMixer(&hw) || !hw)
        return;

    count = paCount(hw);
    if (!count) {
        PAL_DBG(LOG_TAG, "no Awinic PAs on this sound card");
        return;
    }

    mPresent = true;

    re = calibratedRe();
    for (int ch = 0; ch < count; ch++) {
        if (ch < (int)re.size() && re[ch]) {
            PAL_INFO(LOG_TAG, "ch%d: calibrated Re %d mOhm", ch, re[ch]);
            valid++;
        } else {
            PAL_INFO(LOG_TAG, "ch%d: not calibrated", ch);
        }
    }

    if (valid == count)
        return;

    PAL_INFO(LOG_TAG, "%d of %d PA channel(s) calibrated", valid, count);
    std::lock_guard<std::mutex> lock(mLock);
    mStop = false;
    if (!mAutoThread.joinable())
        mAutoThread = std::thread(&SonyAwinicCal::autoCalibration, this);
}

void SonyAwinicCal::deinit() {
    {
        std::lock_guard<std::mutex> lock(mLock);
        mStop = true;
    }

    mCond.notify_all();
    if (mAutoThread.joinable())
        mAutoThread.join();
}

} /* namespace */

void sonyAwinicCalInit(void) {
    SonyAwinicCal::get().init();
}

void sonyAwinicCalDeinit(void) {
    SonyAwinicCal::get().deinit();
}

bool sonyAwinicCalPresent(void) {
    /* the PAs are known once the sound card is up: look them up once */
    static const bool present = [] {
        std::shared_ptr<ResourceManager> rm = ResourceManager::getInstance();
        struct mixer *hw = nullptr;

        return rm && !rm->getHwAudioMixer(&hw) && hw && paCount(hw) > 0;
    }();

    return present;
}

void sonyAwinicCalViStarted(void) {
    SonyAwinicCal::get().viFeedbackStarted();
}

void sonyAwinicCalPrepareSession(struct mixer *mixer, int device, const char *intf_name) {
    SonyAwinicCal::get().prepareSession(mixer, device, intf_name);
}
