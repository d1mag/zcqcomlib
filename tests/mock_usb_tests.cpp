#include "zzenocandriver.h"

#include <libusb.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

enum class MockMode {
    Empty,
    DescriptorFailure,
    UnsupportedDevice,
    EnumerationFailure
};

struct FakeDevice {
    int marker;
};

MockMode mock_mode = MockMode::Empty;
FakeDevice fake_device{0};
int device_list_calls = 0;
int descriptor_calls = 0;
int free_list_calls = 0;

void resetMock(MockMode mode)
{
    mock_mode = mode;
    device_list_calls = 0;
    descriptor_calls = 0;
    free_list_calls = 0;
}

void check(bool condition, const char* message)
{
    if (!condition) {
        std::fprintf(stderr, "FAILED: %s\n", message);
        std::exit(EXIT_FAILURE);
    }
}

void checkNoChannels(MockMode mode)
{
    resetMock(mode);
    ZZenoCANDriver driver;

    check(driver.getNumberOfChannels() == 0, "mock discovery must not produce CAN channels");
    check(device_list_calls == 1, "driver construction must query the mocked USB list");
    check(!driver.enumerateDevices(), "repeating unchanged discovery must report no change");
    check(device_list_calls == 2, "explicit enumeration must query the mocked USB list");

    if (mode == MockMode::DescriptorFailure || mode == MockMode::UnsupportedDevice) {
        check(descriptor_calls == 2, "each mock device should have its descriptor checked");
        check(free_list_calls == 2, "successful USB lists must be freed");
    }
}

} // namespace

extern "C" ssize_t LIBUSB_CALL libusb_get_device_list(libusb_context*,
                                                       libusb_device*** list)
{
    ++device_list_calls;
    *list = nullptr;

    if (mock_mode == MockMode::EnumerationFailure) {
        return LIBUSB_ERROR_IO;
    }
    if (mock_mode == MockMode::Empty) {
        return 0;
    }

    *list = new libusb_device*[1];
    (*list)[0] = reinterpret_cast<libusb_device*>(&fake_device);
    return 1;
}

extern "C" int LIBUSB_CALL libusb_get_device_descriptor(
    libusb_device* device, libusb_device_descriptor* descriptor)
{
    ++descriptor_calls;
    if (device != reinterpret_cast<libusb_device*>(&fake_device)) {
        return LIBUSB_ERROR_INVALID_PARAM;
    }
    if (mock_mode == MockMode::DescriptorFailure) {
        return LIBUSB_ERROR_NO_DEVICE;
    }

    std::memset(descriptor, 0, sizeof(*descriptor));
    descriptor->idVendor = 0x1234;
    descriptor->idProduct = 0x5678;
    return LIBUSB_SUCCESS;
}

extern "C" void LIBUSB_CALL libusb_free_device_list(libusb_device** list, int)
{
    ++free_list_calls;
    delete[] list;
}

int main()
{
    checkNoChannels(MockMode::Empty);
    checkNoChannels(MockMode::DescriptorFailure);
    checkNoChannels(MockMode::UnsupportedDevice);

    resetMock(MockMode::EnumerationFailure);
    ZZenoCANDriver driver;
    check(device_list_calls == 1, "driver construction must call mocked enumeration");
    check(!driver.enumerateDevices(), "USB enumeration failures must be reported");
    check(device_list_calls == 2, "failed explicit enumeration must reach the mock");
    check(free_list_calls == 0, "failed USB enumeration must not free an invalid list");

    return EXIT_SUCCESS;
}
