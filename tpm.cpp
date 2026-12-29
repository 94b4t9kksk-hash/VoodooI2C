// VoodooI2CTouchpadMouse v2: minimal polled HID-over-I2C touchpad driver.
// Precision-touchpad mode: move, physical click, tap, two-finger tap/click (right), two-finger scroll.
// No interrupts and no VoodooInput. Boot-args: -vtpm-off disables, -vtpm-mouse forces plain mouse mode.
#include <IOKit/IOLib.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/hidsystem/IOHIPointing.h>
#include <pexpert/pexpert.h>

#include "VoodooI2C/VoodooI2C/VoodooI2CDevice/VoodooI2CDeviceNub.hpp"

#define TPM_LOG(fmt, ...) IOLog("VoodooI2CTouchpadMouse: " fmt "\n", ##__VA_ARGS__)

static const UInt32 kBusyMs = 5;
static const UInt32 kIdleMs = 10;
static const UInt32 kMaxReadErrors = 5;
static const UInt16 kMaxInput = 256;
static const UInt16 kMaxReportDesc = 4096;
static const int kSlots = 5;
static const UInt64 kExpireNs = 100ULL * 1000 * 1000;
static const UInt64 kTapNs = 200ULL * 1000 * 1000;
static const UInt32 kSamples = 64;
static const UInt32 kSampleBytes = 24;
static const UInt64 kTwoFingerTapNs = 300ULL * 1000 * 1000;
static const UInt64 kReleaseNs = 40ULL * 1000 * 1000;
static const UInt32 kLogEntries = 96;

struct TpmField {
    UInt32 offset;
    UInt32 size;
    SInt32 max;
};

struct TpmFinger {
    TpmField tip, id, x, y;
};

struct TpmLayout {
    UInt8 mouse_id;
    TpmField mouse_button, mouse_x, mouse_y;
    UInt8 pad_id;
    TpmField pad_button, count;
    int fingers;
    TpmFinger finger[kSlots];
    UInt8 mode_id;
    TpmField mode;
    UInt32 mode_report_bits;
};

struct TpmContact {
    bool active;
    UInt32 id;
    SInt32 x, y, start_x, start_y;
    UInt64 seen;
};

static UInt16 le16(const UInt8* p) {
    return static_cast<UInt16>(p[0] | (p[1] << 8));
}

static SInt32 iabs(SInt32 v) {
    return v < 0 ? -v : v;
}

static bool parseLayout(const UInt8* d, UInt16 length, TpmLayout* out) {
    UInt32 input_bits[256] = {0};
    UInt32 feature_bits[256] = {0};
    UInt32 page = 0, report_size = 0, report_count = 0, report_id = 0;
    SInt32 logical_max = 0;
    UInt32 usages[16];
    UInt32 usage_count = 0, usage_min = 0;
    bool has_min = false;
    int depth = 0, app_depth = 0, finger_depth = 0, slot = -1;
    UInt32 app = 0;

    bzero(out, sizeof(*out));

    for (UInt32 i = 0; i < length;) {
        UInt8 prefix = d[i++];
        if (prefix == 0xFE) {
            if (i >= length)
                break;
            i += 2 + d[i];
            continue;
        }
        UInt32 n = prefix & 3;
        if (n == 3)
            n = 4;
        if (i + n > length)
            break;
        UInt32 value = 0;
        for (UInt32 k = 0; k < n; k++)
            value |= static_cast<UInt32>(d[i + k]) << (8 * k);
        i += n;

        UInt8 type = (prefix >> 2) & 3;
        UInt8 tag = prefix >> 4;

        if (type == 1) {
            if (tag == 0) page = value;
            else if (tag == 2) logical_max = static_cast<SInt32>(value);
            else if (tag == 7) report_size = value;
            else if (tag == 8) report_id = value & 0xFF;
            else if (tag == 9) report_count = value;
        } else if (type == 2) {
            if (tag == 0 && usage_count < 16) usages[usage_count++] = value;
            else if (tag == 1) { usage_min = value; has_min = true; }
        } else if (type == 0) {
            UInt32 last = usage_count ? usages[usage_count - 1] : 0;
            if (tag == 10) {
                depth++;
                if (value == 1) {
                    app = (page << 16) | last;
                    app_depth = depth;
                } else if (value == 2 && app == 0x000D0005 && page == 0x0D && last == 0x22 && out->fingers < kSlots) {
                    slot = out->fingers++;
                    finger_depth = depth;
                }
            } else if (tag == 12) {
                if (depth == finger_depth) {
                    finger_depth = 0;
                    slot = -1;
                }
                if (depth == app_depth) {
                    app_depth = 0;
                    app = 0;
                }
                depth--;
            } else if (tag == 8 || tag == 11) {
                if (report_size > 32 || report_count > 2048)
                    return false;
                UInt32* bits = tag == 8 ? input_bits : feature_bits;
                for (UInt32 k = 0; !(value & 1) && k < report_count && k < 32; k++) {
                    UInt32 usage = 0;
                    if (usage_count)
                        usage = usages[k < usage_count ? k : usage_count - 1];
                    else if (has_min)
                        usage = usage_min + k;
                    TpmField f = { bits[report_id] + k * report_size, report_size, logical_max };
                    UInt32 full = (page << 16) | usage;
                    UInt8 id = static_cast<UInt8>(report_id);
                    if (tag == 8 && app == 0x00010002) {
                        if (full == 0x00090001) { out->mouse_button = f; out->mouse_id = id; }
                        if (full == 0x00010030) { out->mouse_x = f; out->mouse_id = id; }
                        if (full == 0x00010031) { out->mouse_y = f; out->mouse_id = id; }
                    } else if (tag == 8 && app == 0x000D0005) {
                        if (full == 0x00090001) { out->pad_button = f; out->pad_id = id; }
                        if (full == 0x000D0054) { out->count = f; out->pad_id = id; }
                        if (slot >= 0) {
                            TpmFinger* finger = &out->finger[slot];
                            if (full == 0x000D0042) { finger->tip = f; out->pad_id = id; }
                            if (full == 0x000D0051) finger->id = f;
                            if (full == 0x00010030) finger->x = f;
                            if (full == 0x00010031) finger->y = f;
                        }
                    } else if (tag == 11 && full == 0x000D0052) {
                        out->mode = f;
                        out->mode_id = id;
                    }
                }
                bits[report_id] += report_size * report_count;
            }
            usage_count = 0;
            has_min = false;
        }
    }

    out->mode_report_bits = feature_bits[out->mode_id];
    return true;
}

static SInt32 readField(const UInt8* data, UInt32 length, TpmField f, bool is_signed) {
    if (!f.size || f.offset + f.size > length * 8)
        return 0;
    UInt32 value = 0;
    for (UInt32 b = 0; b < f.size; b++) {
        UInt32 bit = f.offset + b;
        value |= static_cast<UInt32>((data[bit / 8] >> (bit % 8)) & 1) << b;
    }
    if (is_signed && f.size < 32 && (value & (1U << (f.size - 1))))
        value |= ~((1U << f.size) - 1);
    return static_cast<SInt32>(value);
}

class VoodooI2CTouchpadMouse : public IOHIPointing {
    OSDeclareDefaultStructors(VoodooI2CTouchpadMouse);

 public:
    bool start(IOService* provider) override;
    void stop(IOService* provider) override;

 protected:
    IOItemCount buttonCount() override { return 2; }
    IOFixed resolution() override { return 400 << 16; }

 private:
    VoodooI2CDeviceNub* nub {nullptr};
    IOWorkLoop* loop {nullptr};
    IOTimerEventSource* timer {nullptr};
    TpmLayout layout {};
    bool precision {false};
    UInt16 input_length {0};
    UInt16 command_register {0};
    UInt16 data_register {0};
    UInt32 errors {0};
    UInt32 logged {0};
    UInt32 repeats {0};
    UInt8 report[kMaxInput] {};
    UInt8 previous[kMaxInput] {};

    // diagnostics, shown by: ioreg -r -c VoodooI2CTouchpadMouse -l
    UInt8 samples[kSamples * kSampleBytes] {};
    UInt32 signatures[kSamples] {};
    UInt32 sample_count {0};
    UInt32 total_reports {0};
    UInt32 button_events {0};
    UInt64 release_since {0};
    // one line per button change: ms, source (1 pad, 2 tap, 3 expired, 4 debounce), buttons, fingers, button byte
    struct { UInt32 ms; UInt8 source, buttons, fingers, raw; } button_log[kLogEntries] {};
    UInt32 log_count {0};
    UInt32 two_finger_frames {0};  // reports whose contact count was 2 or more
    bool dirty {false};
    UInt64 published {0};

    TpmContact contacts[kSlots] {};
    UInt64 touch_start {0};
    int most_fingers {0};
    bool moved {false};
    bool clicked {false};
    UInt32 held {0};
    SInt64 move_x {0}, move_y {0}, scroll_x {0}, scroll_y {0};

    bool setup();
    bool sendCommand(UInt8 opcode);
    bool enablePrecisionMode();
    void readInputMode();
    void recordSample(UInt16 length);
    void publish(UInt64 now);
    void noteButton(UInt8 source, UInt32 buttons, UInt8 raw);
    bool inRightCorner();
    void poll(IOTimerEventSource* sender);
    void handlePad(const UInt8* data, UInt32 size, UInt64 now);
    void handleMouse(const UInt8* data, UInt32 size);
    int activeContacts();
    void finishTouch(UInt64 end);
    void emit(int dx, int dy, UInt32 buttons);
    void teardown();
};

#define super IOHIPointing
OSDefineMetaClassAndStructors(VoodooI2CTouchpadMouse, IOHIPointing);

bool VoodooI2CTouchpadMouse::sendCommand(UInt8 opcode) {
    UInt8 command[4] = {
        static_cast<UInt8>(command_register & 0xFF),
        static_cast<UInt8>(command_register >> 8),
        0x00,
        opcode,
    };
    return nub->writeI2C(command, sizeof(command)) == kIOReturnSuccess;
}

// SET_REPORT(Feature, Input Mode = 3): the Windows precision touchpad switch
bool VoodooI2CTouchpadMouse::enablePrecisionMode() {
    UInt32 payload = (layout.mode_report_bits + 7) / 8;
    if (!layout.mode.size || layout.mode.size > 16 || layout.mode.offset % 8 || !payload || payload > 16)
        return false;

    UInt8 packet[32] = {0};
    UInt16 n = 0;
    packet[n++] = command_register & 0xFF;
    packet[n++] = command_register >> 8;
    packet[n++] = static_cast<UInt8>(0x30 | (layout.mode_id < 15 ? layout.mode_id : 15));
    packet[n++] = 0x03;
    if (layout.mode_id >= 15)
        packet[n++] = layout.mode_id;
    packet[n++] = data_register & 0xFF;
    packet[n++] = data_register >> 8;
    UInt32 size = 2 + 1 + payload;
    packet[n++] = size & 0xFF;
    packet[n++] = size >> 8;
    packet[n++] = layout.mode_id;
    packet[n + layout.mode.offset / 8] = 3;
    n += payload;
    IOReturn result = nub->writeI2C(packet, n);
    setProperty("TPMModeWrite", static_cast<UInt32>(result), 32);
    setProperty("TPMModePacket", packet, n);
    return result == kIOReturnSuccess;
}

// GET_REPORT(Feature, Input Mode): what the device says its mode is
void VoodooI2CTouchpadMouse::readInputMode() {
    if (!layout.mode.size)
        return;
    UInt8 packet[8] = {0};
    UInt16 n = 0;
    packet[n++] = command_register & 0xFF;
    packet[n++] = command_register >> 8;
    packet[n++] = static_cast<UInt8>(0x30 | (layout.mode_id < 15 ? layout.mode_id : 15));
    packet[n++] = 0x02;
    if (layout.mode_id >= 15)
        packet[n++] = layout.mode_id;
    packet[n++] = data_register & 0xFF;
    packet[n++] = data_register >> 8;
    UInt8 answer[8] = {0};
    IOReturn result = nub->writeReadI2C(packet, n, answer, sizeof(answer));
    setProperty("TPMModeReadResult", static_cast<UInt32>(result), 32);
    setProperty("TPMModeReadBack", answer, sizeof(answer));
}

// Keep the first report of every distinct kind, so clicks and second fingers are not overwritten
void VoodooI2CTouchpadMouse::recordSample(UInt16 length) {
    total_reports++;
    dirty = true;
    UInt32 signature = static_cast<UInt32>(report[2]) << 24;
    if (report[2] == layout.pad_id && precision) {
        const UInt8* data = report + 3;
        UInt32 size = length - 3;
        signature |= (readField(data, size, layout.finger[0].tip, false) & 1) |
                     ((readField(data, size, layout.finger[0].id, false) & 0xF) << 1) |
                     ((readField(data, size, layout.count, false) & 0xF) << 5) |
                     ((readField(data, size, layout.pad_button, false) & 1) << 9);
    } else {
        signature |= report[3] | (static_cast<UInt32>(length) << 8);
    }
    for (UInt32 i = 0; i < sample_count; i++)
        if (signatures[i] == signature)
            return;
    if (sample_count >= kSamples)
        return;
    signatures[sample_count] = signature;
    memcpy(samples + sample_count * kSampleBytes, report, length < kSampleBytes ? length : kSampleBytes);
    sample_count++;
}

void VoodooI2CTouchpadMouse::noteButton(UInt8 source, UInt32 buttons, UInt8 raw) {
    uint64_t ticks, now;
    clock_get_uptime(&ticks);
    absolutetime_to_nanoseconds(ticks, &now);
    auto* e = &button_log[log_count++ % kLogEntries];
    e->ms = static_cast<UInt32>(now / 1000000);
    e->source = source;
    e->buttons = static_cast<UInt8>(buttons);
    e->fingers = static_cast<UInt8>(activeContacts());
    e->raw = raw;
    dirty = true;
}

void VoodooI2CTouchpadMouse::publish(UInt64 now) {
    if (!dirty || now - published < 500ULL * 1000 * 1000)
        return;
    dirty = false;
    published = now;
    setProperty("TPMReportCount", total_reports, 32);
    setProperty("TPMButtonEvents", button_events, 32);
    setProperty("TPMButtonLog", button_log, (log_count < kLogEntries ? log_count : kLogEntries) * sizeof(button_log[0]));
    setProperty("TPMButtonLogCount", log_count, 32);
    setProperty("TPMTwoFingerFrames", two_finger_frames, 32);
    setProperty("TPMSamples", samples, sample_count * kSampleBytes);
}

bool VoodooI2CTouchpadMouse::setup() {
    OSObject* result = nullptr;
    if (nub->evaluateDSM(I2C_DSM_HIDG, HIDG_DESC_INDEX, &result) != kIOReturnSuccess) {
        OSSafeReleaseNULL(result);
        TPM_LOG("_DSM failed");
        return false;
    }
    OSNumber* number = OSDynamicCast(OSNumber, result);
    if (!number) {
        OSSafeReleaseNULL(result);
        TPM_LOG("_DSM did not return a number");
        return false;
    }
    UInt16 address = number->unsigned16BitValue();
    OSSafeReleaseNULL(result);

    UInt8 reg[2] = { static_cast<UInt8>(address & 0xFF), static_cast<UInt8>(address >> 8) };
    UInt8 desc[30] = {0};
    if (nub->writeReadI2C(reg, sizeof(reg), desc, sizeof(desc)) != kIOReturnSuccess || le16(desc) != sizeof(desc)) {
        TPM_LOG("could not read the HID descriptor");
        return false;
    }

    UInt16 report_desc_length = le16(desc + 4);
    UInt16 report_desc_register = le16(desc + 6);
    input_length = le16(desc + 10);
    command_register = le16(desc + 16);
    data_register = le16(desc + 18);
    TPM_LOG("v2 vendor 0x%04x product 0x%04x report descriptor %u, max input %u",
            le16(desc + 20), le16(desc + 22), report_desc_length, input_length);

    if (input_length < 5 || input_length > kMaxInput || !report_desc_length || report_desc_length > kMaxReportDesc) {
        TPM_LOG("unexpected descriptor sizes");
        return false;
    }

    UInt8* report_desc = static_cast<UInt8*>(IOMalloc(report_desc_length));
    if (!report_desc)
        return false;
    reg[0] = report_desc_register & 0xFF;
    reg[1] = report_desc_register >> 8;
    bool parsed = nub->writeReadI2C(reg, sizeof(reg), report_desc, report_desc_length) == kIOReturnSuccess &&
                  parseLayout(report_desc, report_desc_length, &layout);
    setProperty("TPMReportDescriptor", report_desc, report_desc_length);
    IOFree(report_desc, report_desc_length);
    if (!parsed) {
        TPM_LOG("could not parse the report descriptor");
        return false;
    }

    TpmFinger* f = &layout.finger[0];
    TPM_LOG("mouse id %u; pad id %u slots %d tip @%u id @%u x @%u/%u max %d y @%u/%u max %d count @%u button @%u; mode id %u",
            layout.mouse_id, layout.pad_id, layout.fingers, f->tip.offset, f->id.offset, f->x.offset, f->x.size,
            f->x.max, f->y.offset, f->y.size, f->y.max, layout.count.offset, layout.pad_button.offset, layout.mode_id);

    if (!sendCommand(0x08)) {  // SET_POWER on
        TPM_LOG("SET_POWER failed");
        return false;
    }
    IOSleep(10);
    if (!sendCommand(0x01)) {  // RESET
        TPM_LOG("RESET failed");
        return false;
    }
    IOSleep(100);
    nub->readI2C(report, input_length);  // consume the reset response

    int value[4];
    bool force_mouse = PE_parse_boot_argn("-vtpm-mouse", &value, sizeof(value));
    if (!force_mouse && layout.fingers && f->tip.size && f->x.size && f->y.size && f->x.max > 0 && f->y.max > 0)
        precision = enablePrecisionMode();
    IOSleep(20);
    readInputMode();
    TPM_LOG("%s mode", precision ? "precision touchpad" : "mouse");
    setProperty("TPMVersion", "6");
    setProperty("TPMMode", precision ? "precision" : "mouse");
    char summary[256] = {0};
    snprintf(summary, sizeof(summary),
             "mouse %u; pad %u slots %d tip @%u/%u id @%u/%u x @%u/%u max %d y @%u/%u max %d count @%u/%u button @%u/%u; mode %u @%u/%u bits %u",
             layout.mouse_id, layout.pad_id, layout.fingers, f->tip.offset, f->tip.size, f->id.offset, f->id.size,
             f->x.offset, f->x.size, f->x.max, f->y.offset, f->y.size, f->y.max, layout.count.offset,
             layout.count.size, layout.pad_button.offset, layout.pad_button.size, layout.mode_id,
             layout.mode.offset, layout.mode.size, layout.mode_report_bits);
    setProperty("TPMLayout", summary);

    return precision || (layout.mouse_x.size && layout.mouse_y.size);
}

bool VoodooI2CTouchpadMouse::start(IOService* provider) {
    int value[4];
    if (PE_parse_boot_argn("-vtpm-off", &value, sizeof(value)))
        return false;

    nub = OSDynamicCast(VoodooI2CDeviceNub, provider);
    if (!nub || !super::start(provider))
        return false;

    setProperty("HIDPointerAccelerationType", "HIDMouseAcceleration");

    if (!setup()) {
        super::stop(provider);
        return false;
    }

    loop = IOWorkLoop::workLoop();
    timer = loop ? IOTimerEventSource::timerEventSource(this, OSMemberFunctionCast(IOTimerEventSource::Action, this, &VoodooI2CTouchpadMouse::poll)) : nullptr;
    if (!timer || loop->addEventSource(timer) != kIOReturnSuccess) {
        TPM_LOG("could not create the polling timer");
        teardown();
        super::stop(provider);
        return false;
    }

    timer->setTimeoutMS(kIdleMs);
    registerService();
    TPM_LOG("started");
    return true;
}

void VoodooI2CTouchpadMouse::emit(int dx, int dy, UInt32 buttons) {
    uint64_t now;
    clock_get_uptime(&now);
    if (buttons) {
        button_events++;
        dirty = true;
    }
    dispatchRelativePointerEvent(dx, dy, buttons, *reinterpret_cast<AbsoluteTime*>(&now));
}

int VoodooI2CTouchpadMouse::activeContacts() {
    int n = 0;
    for (int i = 0; i < kSlots; i++)
        n += contacts[i].active ? 1 : 0;
    return n;
}

// Pressing with one finger in the bottom right corner is a right click
bool VoodooI2CTouchpadMouse::inRightCorner() {
    for (int i = 0; i < kSlots; i++)
        if (contacts[i].active)
            return contacts[i].x > layout.finger[0].x.max * 6 / 10 && contacts[i].y > layout.finger[0].y.max * 7 / 10;
    return false;
}

// All fingers are up: a short touch that did not move is a tap
void VoodooI2CTouchpadMouse::finishTouch(UInt64 end) {
    if (most_fingers && !moved && !clicked && !held && end - touch_start < (most_fingers >= 2 ? kTwoFingerTapNs : kTapNs)) {
        noteButton(2, most_fingers >= 2 ? 2 : 1, 0);
        emit(0, 0, most_fingers >= 2 ? 2 : 1);
        IOSleep(10);
        emit(0, 0, 0);
    }
    most_fingers = 0;
    moved = clicked = false;
    move_x = move_y = scroll_x = scroll_y = 0;
}

void VoodooI2CTouchpadMouse::handlePad(const UInt8* data, UInt32 size, UInt64 now) {
    int slots = layout.fingers;
    if (slots > 1 && layout.count.size) {
        int count = readField(data, size, layout.count, false);
        if (count > 0 && count < slots)
            slots = count;
    }

    SInt32 max_x = layout.finger[0].x.max;
    SInt32 max_y = layout.finger[0].y.max;
    SInt32 sum_x = 0, sum_y = 0;
    bool had_fingers = activeContacts() > 0;

    for (int s = 0; s < slots; s++) {
        const TpmFinger* f = &layout.finger[s];
        bool tip = readField(data, size, f->tip, false) != 0;
        UInt32 id = f->id.size ? readField(data, size, f->id, false) : s;
        SInt32 x = readField(data, size, f->x, false);
        SInt32 y = readField(data, size, f->y, false);

        TpmContact* c = nullptr;
        TpmContact* spare = nullptr;
        for (int i = 0; i < kSlots; i++) {
            if (contacts[i].active && contacts[i].id == id)
                c = &contacts[i];
            else if (!contacts[i].active && !spare)
                spare = &contacts[i];
        }

        if (!tip) {
            if (c)
                c->active = false;
            continue;
        }
        if (!c) {
            if (!spare)
                continue;
            *spare = { true, id, x, y, x, y, now };
            continue;
        }
        // a large jump is a new touch whose lift report was missed
        if (iabs(x - c->x) + iabs(y - c->y) > max_x / 5) {
            c->start_x = x;
            c->start_y = y;
        } else {
            sum_x += x - c->x;
            sum_y += y - c->y;
        }
        if (iabs(x - c->start_x) + iabs(y - c->start_y) > max_x / 50)
            moved = true;
        c->x = x;
        c->y = y;
        c->seen = now;
    }

    int n = activeContacts();
    if (!had_fingers && n)
        touch_start = now;
    if (n > most_fingers)
        most_fingers = n;
    // the first report of a frame says how many fingers it has, even if the next one is missed
    int reported = layout.count.size ? static_cast<int>(readField(data, size, layout.count, false)) : 0;
    if (reported >= 2) {
        two_finger_frames++;
        dirty = true;
        if (n && reported > most_fingers)
            most_fingers = reported;
    }

    UInt32 buttons = held;
    bool raw = layout.pad_button.size && readField(data, size, layout.pad_button, false);
    if (raw || !held)
        release_since = 0;
    else if (!release_since)
        release_since = now;
    bool pressed = raw || (held && n && now - release_since < kReleaseNs);
    if (pressed && !held) {
        buttons = (n >= 2 || reported >= 2 || (n == 1 && inRightCorner())) ? 2 : 1;
        clicked = true;
    } else if (!pressed) {
        buttons = 0;
    }

    int dx = 0, dy = 0;
    // while a button is held any finger drags; otherwise only a touch that stayed single moves
    if (buttons || (n == 1 && most_fingers == 1)) {
        move_x += static_cast<SInt64>(sum_x) * 1600;
        move_y += static_cast<SInt64>(sum_y) * 1600;
        dx = static_cast<int>(move_x / max_x);
        dy = static_cast<int>(move_y / max_x);
        move_x -= static_cast<SInt64>(dx) * max_x;
        move_y -= static_cast<SInt64>(dy) * max_x;
    } else if (n == 2) {
        scroll_x += static_cast<SInt64>(sum_x) * 30;
        scroll_y += static_cast<SInt64>(sum_y) * 30;
        SInt64 step = static_cast<SInt64>(max_y) * 2;
        short ticks_x = static_cast<short>(scroll_x / step);
        short ticks_y = static_cast<short>(scroll_y / step);
        scroll_x -= ticks_x * step;
        scroll_y -= ticks_y * step;
        if (ticks_x || ticks_y) {
            uint64_t stamp;
            clock_get_uptime(&stamp);
            dispatchScrollWheelEvent(static_cast<short>(-ticks_y), static_cast<short>(-ticks_x), 0,
                                     *reinterpret_cast<AbsoluteTime*>(&stamp));
        }
    }

    if (buttons != held)
        noteButton(1, buttons, raw);
    if (dx || dy || buttons != held) {
        held = buttons;
        emit(dx, dy, held);
    }

    if (had_fingers && !n)
        finishTouch(now);
}

void VoodooI2CTouchpadMouse::handleMouse(const UInt8* data, UInt32 size) {
    SInt32 dx = readField(data, size, layout.mouse_x, true);
    SInt32 dy = readField(data, size, layout.mouse_y, true);
    TpmField both = layout.mouse_button;
    both.size = 2;  // bit 0 left, bit 1 right
    UInt32 buttons = readField(data, size, both, false);
    if (dx || dy || buttons != held) {
        held = buttons;
        emit(dx, dy, held);
    }
}

void VoodooI2CTouchpadMouse::poll(IOTimerEventSource* sender) {
    uint64_t ticks, now;
    UInt32 next = kIdleMs;

    for (int i = 0; i < 4; i++) {
        if (nub->readI2C(report, input_length) != kIOReturnSuccess) {
            if (++errors >= kMaxReadErrors) {
                TPM_LOG("%u read errors in a row, polling stopped", errors);
                return;
            }
            sender->setTimeoutMS(500);
            return;
        }
        errors = 0;

        UInt16 length = le16(report);
        if (length < 3 || length > input_length)
            break;

        // Without an interrupt line an old report can be read again
        if (!memcmp(report, previous, length)) {
            if (precision || ++repeats > 1)
                break;
        } else {
            repeats = 0;
            memcpy(previous, report, length);
            if (logged < 120) {
                logged++;
                char hex[3 * 24 + 1] = {0};
                for (UInt16 k = 0; k < length && k < 24; k++)
                    snprintf(hex + 3 * k, 4, "%02x ", report[k]);
                TPM_LOG("report %s", hex);
            }
        }

        recordSample(length);
        clock_get_uptime(&ticks);
        absolutetime_to_nanoseconds(ticks, &now);
        next = kBusyMs;

        if (precision && report[2] == layout.pad_id) {
            handlePad(report + 3, length - 3, now);
        } else if (!precision && (!layout.mouse_id || report[2] == layout.mouse_id)) {
            UInt32 header = layout.mouse_id ? 3 : 2;
            handleMouse(report + header, length - header);
            break;
        }
    }

    // Drop fingers whose lift report never arrived
    clock_get_uptime(&ticks);
    absolutetime_to_nanoseconds(ticks, &now);
    bool dropped = false;
    UInt64 last_seen = 0;
    for (int i = 0; i < kSlots; i++) {
        if (contacts[i].active && now - contacts[i].seen > kExpireNs) {
            contacts[i].active = false;
            dropped = true;
            if (contacts[i].seen > last_seen)
                last_seen = contacts[i].seen;
        }
    }
    if (dropped && !activeContacts()) {
        if (held) {
            noteButton(3, 0, 0);
            held = 0;
            emit(0, 0, 0);
        }
        finishTouch(last_seen);
    }

    // no newer report arrived to end a release
    if (held && release_since && now - release_since >= kReleaseNs) {
        noteButton(4, 0, 0);
        held = 0;
        release_since = 0;
        emit(0, 0, 0);
    }

    publish(now);

    sender->setTimeoutMS(next);
}

void VoodooI2CTouchpadMouse::teardown() {
    if (timer) {
        timer->cancelTimeout();
        if (loop)
            loop->removeEventSource(timer);
        OSSafeReleaseNULL(timer);
    }
    OSSafeReleaseNULL(loop);
}

void VoodooI2CTouchpadMouse::stop(IOService* provider) {
    teardown();
    super::stop(provider);
}
