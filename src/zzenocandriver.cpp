/*
 *             Copyright 2020 by Morgan
 *
 * This software BSD-new. See the included COPYING file for details.
 *
 * License: BSD-new
 * ==============================================================================
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the \<organization\> nor the
 *       names of its contributors may be used to endorse or promote products
 *       derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
 * BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER
 * IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 */

#include "zzenocandriver.h"
#include "zzenolindriver.h"
#include "zusbcontext.h"
#include "zdebug.h"
#include <map>

ZZenoCANDriver::ZZenoCANDriver()
: ZCANDriver("zeno-can-driver", "Zuragon Zeno USB CAN driver"),
  usb_context(new ZUSBContext()),
  enumerate_pending(false), driver_ref_count(0),
  lin_driver(nullptr)
{
    setDriverPriorityOrder(0);
    init();
}

ZZenoCANDriver::~ZZenoCANDriver()
{
}

const std::string ZZenoCANDriver::getObjectText() const
{
    return "Zuragon Zeno USB CAN interface driver";
}

int ZZenoCANDriver::getNumberOfChannels()
{
    std::lock_guard<std::mutex> lock(driver_mutex);
    int channel_count = 0;
    for ( auto device : device_list ) {
        channel_count += device->getCANChannelCount();
    }

    return channel_count;
}

const std::string ZZenoCANDriver::getChannelName(int channel_index)
{
    std::lock_guard<std::mutex> lock(driver_mutex);
    ZRef<ZZenoCANChannel> can_channel =
        static_cast<ZZenoCANChannel*>(getChannelUnlocked(channel_index));
    if ( can_channel == nullptr ) return std::string();
    return can_channel->getObjectText();
}

ZCANChannel* ZZenoCANDriver::getChannel(int channel_index)
{
    std::lock_guard<std::mutex> lock(driver_mutex);
    return getChannelUnlocked(channel_index);
}

ZCANChannel* ZZenoCANDriver::getChannelUnlocked(int channel_index)
{
    int channel_offset = 0;
    for(auto device : device_list) {
        int index = channel_index - channel_offset;
        int channel_count = device->getCANChannelCount();
        if ( index >= 0 && index < channel_count) {
            return device->getCANChannel(index).get();
        }
        channel_offset += channel_count;
    }
    return nullptr;
}

bool ZZenoCANDriver::enumerateDevices()
{
    std::lock_guard<std::mutex> lock(driver_mutex);
    return enumerateDevicesUnlocked();
}

bool ZZenoCANDriver::enumerateDevicesUnlocked()
{
    if ( driver_ref_count != 0 ) {
        zInfo("can't enumerate CAN devices now, driver is busy");
        enumerate_pending = true;
        return false;
    }

    std::vector<ZRef<ZZenoUSBDevice> > new_zeno_can_device_list;
    std::vector<ZRef<ZZenoUSBDevice> > new_zeno_lin_device_list;

    /* Discover devices */
    libusb_device **list;
    ssize_t cnt = libusb_get_device_list(usb_context->getUSBContext(), &list);

    if (cnt < 0) {
        zCritical("failed to enumerate USB devices");
        return false;
    }

    bool device_list_updated = false;
    for (ssize_t i = 0; i < cnt; i++) {
        libusb_device *device = list[i];

        libusb_device_descriptor descriptor{};
        int descriptor_result = libusb_get_device_descriptor(device, &descriptor);
        if (descriptor_result < 0) {
            zError("failed to read USB device descriptor: %s",
                   ZUSBContext::translateLibUSBErrorCode(descriptor_result).c_str());
            continue;
        }
        // qDebug() << "Zeno  USB: " << i << " vendor " << descriptor.idVendor << " product " << descriptor.idProduct;

        std::map<int,std::string>::iterator k;
        if (descriptor.idVendor == ZURAGON_VENDOR_ID &&
            (k = product_id_table.find(descriptor.idProduct)) != product_id_table.end()) {

            ZRef<ZZenoUSBDevice> zeno_usb_device;
            for (const auto& existing_device : device_list) {
                if (!existing_device->isDeviceGoneOrDisconnected() &&
                    existing_device->isSameUSBDevice(device)) {
                    zeno_usb_device = existing_device;
                    break;
                }
            }
            if (zeno_usb_device.get() == nullptr) {
                zeno_usb_device = new ZZenoUSBDevice(this, static_cast<int>(i), device, k->second);
            }

            new_zeno_can_device_list.push_back(zeno_usb_device);
            if (zeno_usb_device->getLINChannelCount() > 0 ) {
                new_zeno_lin_device_list.push_back(zeno_usb_device);
            }
        }
    }

    if ( !new_zeno_lin_device_list.empty() ) {
        if ( lin_driver == nullptr ) {
            lin_driver = new ZZenoLINDriver(this);
        }
        lin_driver->updateDeviceList(new_zeno_lin_device_list);
    }
    else {
        if ( lin_driver != nullptr ) {
            lin_driver = nullptr;

            // VxLINDriverFactory::instance()->dispatchChannelListUpdated();
        }
    }

    if (device_list.size() != new_zeno_can_device_list.size()) {
        device_list_updated = true;
    } else {
        for (std::size_t i = 0; i < device_list.size(); ++i) {
            if (device_list[i].get() != new_zeno_can_device_list[i].get()) {
                device_list_updated = true;
                break;
            }
        }
    }

    device_list = new_zeno_can_device_list;
    device_list.shrink_to_fit();
    libusb_free_device_list(list,1);
    enumerate_pending = false;

    return device_list_updated;
}

void ZZenoCANDriver::driverRef()
{
    std::lock_guard<std::mutex> lock(driver_mutex);
    driver_ref_count++;
}

void ZZenoCANDriver::driverUnref()
{
    std::lock_guard<std::mutex> lock(driver_mutex);
    if (driver_ref_count <= 0) {
        zError("unbalanced CAN driver unref");
        return;
    }
    driver_ref_count--;

    if ( driver_ref_count == 0 && enumerate_pending ) {
        enumerateDevicesUnlocked();
    }
}

std::vector<ZRef<ZZenoUSBDevice> > ZZenoCANDriver::getZenoDeviceList() const
{
    std::lock_guard<std::mutex> lock(driver_mutex);
    return device_list;
}

void ZZenoCANDriver::init()
{
    product_id_table[ZENO_CANUNO_PRODUCT_ID]          = "Zeno CANuno";
    product_id_table[ZENO_CANQUATRO_PRODUCT_ID]       = "Zeno CANquatro";
    product_id_table[ZENO_CANQUATRO_MPCIE_PRODUCT_ID] = "Zeno CANquatro mPCIe";

    ZZenoCANDriver::enumerateDevices();
}
