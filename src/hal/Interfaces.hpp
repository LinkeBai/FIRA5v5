#pragma once
/// @file Interfaces.hpp
/// @brief Hardware Abstraction Layer — plugin interfaces.
/// @date 2026-07-06
///
/// These pure-virtual interfaces allow the same application binary
/// to work with real hardware (Daheng camera, USB340 transmitter)
/// on Windows, or with simulation plugins on any platform.

#include "core/Types.hpp"
#include <opencv2/core.hpp>
#include <memory>
#include <string>

namespace fira::hal {

// ═══════════════════════════════════════════════════════════════
//  Camera Interface
// ═══════════════════════════════════════════════════════════════

struct CameraInfo {
    int width    = 1920;
    int height   = 1200;
    int bayerPattern = 0;  // cv::COLOR_Bayer*2BGR 转换码；0=未检测，由调用方回退
    double fps   = 30.0;
    std::string model;
    std::string serial;
};

class ICamera {
public:
    virtual ~ICamera() = default;

    /// Open / connect to the camera.
    virtual bool open() = 0;

    /// Close / disconnect.
    virtual void close() = 0;

    /// Check if camera is currently opened.
    virtual bool isOpen() const = 0;

    /// Grab one raw frame (Bayer-encoded, 8-bit).
    /// Returns true if a new frame was acquired.
    /// @param frame  Output: CV_8UC1 raw Bayer image.
    virtual bool grab(cv::Mat& frame) = 0;

    /// Get camera information.
    virtual CameraInfo getInfo() const = 0;
};

// ═══════════════════════════════════════════════════════════════
//  Wireless Transmitter Interface
// ═══════════════════════════════════════════════════════════════

class ITransmitter {
public:
    virtual ~ITransmitter() = default;

    /// Initialize the transmitter (open HID device, etc.).
    virtual bool init() = 0;

    /// Check if the transmitter is connected.
    virtual bool isConnected() const = 0;

    /// Set the transmitter frequency (402-527 MHz).
    virtual void setFrequency(int freqHz) = 0;

    /// Get current frequency.
    virtual int getFrequency() const = 0;

    /// Send wheel velocity commands to all 5 robots.
    /// @param commands  Array of 5 wheel velocity pairs.
    virtual void send(const WheelVelocity commands[5]) = 0;

    /// Send stop command (all robots, zero velocity).
    virtual void stop() = 0;
};

// ═══════════════════════════════════════════════════════════════
//  Configuration Store Interface
// ═══════════════════════════════════════════════════════════════

class IConfigStore {
public:
    virtual ~IConfigStore() = default;

    /// Load configuration from file.
    virtual bool load(const std::string& path) = 0;

    /// Save configuration to file.
    virtual bool save(const std::string& path) const = 0;

    /// Get a string value by key.
    virtual std::string getString(const std::string& key,
                                  const std::string& defaultValue = "") const = 0;

    /// Set a string value.
    virtual void setString(const std::string& key,
                           const std::string& value) = 0;

    /// Get a numeric value by key.
    virtual double getDouble(const std::string& key,
                             double defaultValue = 0.0) const = 0;

    /// Set a numeric value.
    virtual void setDouble(const std::string& key, double value) = 0;

    /// Get an integer value by key.
    virtual int getInt(const std::string& key,
                       int defaultValue = 0) const = 0;

    /// Set an integer value.
    virtual void setInt(const std::string& key, int value) = 0;
};

// ═══════════════════════════════════════════════════════════════
//  Factory functions (to be implemented by each plugin)
// ═══════════════════════════════════════════════════════════════

/// Create a camera instance by name.
/// Known names: "daheng" (Windows), "sim" (cross-platform), "opencv" (webcam).
std::unique_ptr<ICamera> createCamera(const std::string& name);

/// Create a transmitter instance by name.
/// Known names: "usb340" (Windows), "sim" (cross-platform).
std::unique_ptr<ITransmitter> createTransmitter(const std::string& name);

/// Create a config store instance by name.
/// Known names: "json" (cross-platform), "ini" (legacy Windows .ini files).
std::unique_ptr<IConfigStore> createConfigStore(const std::string& name);

} // namespace fira::hal
