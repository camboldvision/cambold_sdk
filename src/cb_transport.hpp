/* SPDX-License-Identifier: Apache-2.0 */
#ifndef CB_TRANSPORT_HPP
#define CB_TRANSPORT_HPP

#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#ifdef __APPLE__
#include "cb_macos_usb_capture.hpp"
#endif

struct CbDeviceDescriptor
{
    uint32_t backend = 0;
    uint16_t vendor_id = 0;
    uint16_t product_id = 0;
    uint8_t bus_number = 0;
    uint8_t device_address = 0;
    uint16_t flags = 0;
    std::string id;
    std::string serial;
    std::string product;
    std::string location;
    uint64_t platform_id = 0;
};

struct CbTransportOpenOptions
{
    std::string device_id;
    std::string requested_port;
    uint16_t vendor_id = 0;
    uint16_t product_id = 0;
    bool control = true;
};

class CbTransport
{
  public:
    static std::vector<CbDeviceDescriptor> enumerate(uint16_t vendor_id = 0,
                                                     uint16_t product_id = 0);
    static std::unique_ptr<CbTransport> open(const CbTransportOpenOptions &options,
                                             std::string *error);
    static std::unique_ptr<CbTransport> open(const std::string &requested, bool control,
                                             std::string *error)
    {
        CbTransportOpenOptions options;
        options.requested_port = requested;
        options.control = control;
        return open(options, error);
    }
    ~CbTransport();

    CbTransport(const CbTransport &) = delete;
    CbTransport &operator=(const CbTransport &) = delete;

    bool is_open() const
    {
#ifdef _WIN32
        if (winusb_handle_) return true;
#endif
        return handle_ != nullptr || local_fd_ >= 0;
    }
    const std::string &name() const
    {
        return name_;
    }
    const std::string &device_name() const
    {
        return device_name_;
    }
    const std::string &device_id() const
    {
        return device_id_;
    }
    const std::string &device_serial() const
    {
        return device_serial_;
    }
    const std::string &device_location() const
    {
        return device_location_;
    }
    uint16_t vendor_id() const
    {
        return vendor_id_;
    }
    uint16_t product_id() const
    {
        return product_id_;
    }
    uint8_t bus_number() const
    {
        return bus_number_;
    }
    uint8_t device_address() const
    {
        return device_address_;
    }
    size_t write(const std::vector<uint8_t> &data);
    size_t read(uint8_t *data, size_t capacity, int timeout_ms = 100);
    int resize_terminal(uint16_t columns, uint16_t rows);
    void close();

  private:
    CbTransport() = default;

    struct libusb_context *context_ = nullptr;
    struct libusb_device_handle *handle_ = nullptr;
    int interface_number_ = -1;
    uint8_t endpoint_in_ = 0;
    uint8_t endpoint_out_ = 0;
    uint16_t vendor_id_ = 0;
    uint16_t product_id_ = 0;
    uint8_t bus_number_ = 0;
    uint8_t device_address_ = 0;
    std::string name_;
    std::string device_name_;
    std::string device_id_;
    std::string device_serial_;
    std::string device_location_;
    int local_fd_ = -1;
    int child_pid_ = -1;
#ifdef __APPLE__
    std::shared_ptr<CbMacUsbCapture> macos_capture_;
#endif
#ifdef _WIN32
    struct WinUsbRead;
    std::shared_ptr<WinUsbRead> winusb_read_;
    void *winusb_file_ = nullptr;
    void *winusb_handle_ = nullptr;
#endif
};

#endif
