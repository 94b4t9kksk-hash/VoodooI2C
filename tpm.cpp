// VoodooI2CTouchpadMouse: minimal polled HID-over-I2C touchpad driver (move and click only).
// Leaves the touchpad in its default mouse mode: no multitouch, no interrupts, no VoodooInput.
// Boot-arg -vtpm-off disables it.
#include <IOKit/IOLib.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/hidsystem/IOHIPointing.h>
#include <pexpert/pexpert.h>

#include "VoodooI2C/VoodooI2C/VoodooI2CDevice/VoodooI2CDeviceNub.hpp"

#define TPM_LOG(fmt, ...) IOLog("VoodooI2CTouchpadMouse: " fmt "\n", ##__VA_ARGS__)

static const UInt32 kPollMs = 10;
static const UInt32 kMaxReadErrors = 5;
static const UInt16 kMaxInput = 256;
static const UInt16 kMaxReportDesc = 4096;

struct TpmField {
    UInt32 offset;
    UInt32 size;
};

struct TpmLayout {
    UInt8 report_id;
    TpmField button, x, y;
};

static UInt16 le16(const UInt8* p) {
    return static_cast<UInt16>(p[0] | (p[1] << 8));
}

// Find the input report of the Mouse application collection
static bool parseMouseLayout(const UInt8* d, UInt16 length, TpmLayout* out) {
    UInt32 offsets[256] = {0};
    UInt32 page = 0, report_size = 0, report_count = 0, report_id = 0;
    UInt32 usages[16];
    UInt32 usage_count = 0, usage_min = 0;
    bool has_min = false;
    int depth = 0, mouse_depth = 0;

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
            else if (tag == 7) report_size = value;
            else if (tag == 8) report_id = value & 0xFF;
            else if (tag == 9) report_count = value;
        } else if (type == 2) {
            if (tag == 0 && usage_count < 16) usages[usage_count++] = value;
            else if (tag == 1) { usage_min = value; has_min = true; }
        } else if (type == 0) {
            if (tag == 10) {
                depth++;
                if (value == 1 && page == 1 && usage_count && usages[usage_count - 1] == 2)
                    mouse_depth = depth;
            } else if (tag == 12) {
                if (depth == mouse_depth)
                    mouse_depth = 0;
                depth--;
            } else if (tag == 8) {
                if (report_size > 32 || report_count > 1024)
                    return false;
                if (mouse_depth && !(value & 1) && (!out->x.size || out->report_id == report_id)) {
                    for (UInt32 k = 0; k < report_count; k++) {
                        UInt32 usage = 0;
                        if (usage_count)
                            usage = usages[k < usage_count ? k : usage_count - 1];
                        else if (has_min)
                            usage = usage_min + k;
                        TpmField f = { offsets[report_id] + k * report_size, report_size };
                        if (page == 9 && usage == 1) { out->button = f; out->report_id = static_cast<UInt8>(report_id); }
                        if (page == 1 && usage == 0x30) { out->x = f; out->report_id = static_cast<UInt8>(report_id); }
                        if (page == 1 && usage == 0x31) { out->y = f; out->report_id = static_cast<UInt8>(report_id); }
                    }
                }
                offsets[report_id] += report_size * report_count;
            }
            usage_count = 0;
            has_min = false;
        }
    }

    return out->x.size && out->y.size;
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
    IOItemCount buttonCount() override { return 1; }
    IOFixed resolution() override { return 400 << 16; }

 private:
    VoodooI2CDeviceNub* nub {nullptr};
    IOWorkLoop* loop {nullptr};
    IOTimerEventSource* timer {nullptr};
    TpmLayout layout {};
    UInt16 input_length {0};
    UInt16 command_register {0};
    UInt32 errors {0};
    UInt32 logged {0};
    UInt32 last_buttons {0};
    UInt8 report[kMaxInput] {};

    bool setup();
    bool sendCommand(UInt8 opcode);
    void poll(IOTimerEventSource* sender);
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
    TPM_LOG("vendor 0x%04x product 0x%04x report descriptor %u, max input %u",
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
                  parseMouseLayout(report_desc, report_desc_length, &layout);
    IOFree(report_desc, report_desc_length);
    if (!parsed) {
        TPM_LOG("no mouse report in the report descriptor");
        return false;
    }
    TPM_LOG("mouse report id %u, button @%u, x @%u/%u, y @%u/%u", layout.report_id,
            layout.button.offset, layout.x.offset, layout.x.size, layout.y.offset, layout.y.size);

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
    return true;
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

    timer->setTimeoutMS(kPollMs);
    registerService();
    TPM_LOG("started, polling every %u ms", kPollMs);
    return true;
}

void VoodooI2CTouchpadMouse::poll(IOTimerEventSource* sender) {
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
    UInt32 header = layout.report_id ? 3 : 2;
    if (length > header && length <= input_length && (!layout.report_id || report[2] == layout.report_id)) {
        const UInt8* data = report + header;
        UInt32 size = length - header;
        SInt32 dx = readField(data, size, layout.x, true);
        SInt32 dy = readField(data, size, layout.y, true);
        UInt32 buttons = readField(data, size, layout.button, false) & 1;

        if (logged < 10) {
            logged++;
            TPM_LOG("report len %u dx %d dy %d button %u", length, dx, dy, buttons);
        }

        if (dx || dy || buttons != last_buttons) {
            uint64_t now;
            clock_get_uptime(&now);
            dispatchRelativePointerEvent(dx, dy, buttons, *reinterpret_cast<AbsoluteTime*>(&now));
            last_buttons = buttons;
        }
    }

    sender->setTimeoutMS(kPollMs);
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
