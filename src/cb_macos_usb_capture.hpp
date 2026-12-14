/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include <cstdint>
#include <memory>
#include <string>

class CbMacUsbCapture
{
  public:
    static std::shared_ptr<CbMacUsbCapture> acquire(bool required, std::string *error)
    {
        return acquire(std::string(), 0, 0, required, error);
    }
    static std::shared_ptr<CbMacUsbCapture> acquire(const std::string &device_id,
                                                    uint16_t vendor_id, uint16_t product_id,
                                                    bool required, std::string *error);
    ~CbMacUsbCapture();

    CbMacUsbCapture(const CbMacUsbCapture &) = delete;
    CbMacUsbCapture &operator=(const CbMacUsbCapture &) = delete;

  private:
    CbMacUsbCapture() = default;
    struct Device;
    struct Registry;
    static Registry &registry();
    Device *device_ = nullptr;
};
