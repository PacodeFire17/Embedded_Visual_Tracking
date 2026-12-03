#pragma once

#include <string>

/**
 * @file imx500_network.hpp
 * @brief Loading of the neural network (.rpk) on the IMX500 sensor through its V4L2 sub-device.
 *
 * libcamera does not offer a public API to choose the network, so this does what picamera2
 * does: it sets two private V4L2 controls of the imx500 kernel driver.
 */

namespace imx500
{
    /**
     * @brief Handle to the IMX500 V4L2 sub-device, used to load the network on the sensor.
     *
     * Create it BEFORE the libcamera CameraManager starts (as picamera2 does) and keep it
     * alive until the camera is released.
     */
    class NetworkLoader
    {
    public:
        /**
         * @brief Finds /dev/v4l-subdevN of the IMX500 and opens it.
         *
         * Scans /sys/class/video4linux/v4l-subdev0..31 for the sub-device whose kernel module is "imx500".
         * @throws std::runtime_error if no such sub-device exists or it cannot be opened.
         */
        NetworkLoader();
        /// Closes the sub-device.
        ~NetworkLoader();
        NetworkLoader(const NetworkLoader &) = delete;
        NetworkLoader &operator=(const NetworkLoader &) = delete;

        /**
         * @brief Gives the .rpk file to the driver; the upload to the sensor starts with the stream.
         * @param rpkPath Path of the network firmware file (.rpk).
         * @throws std::runtime_error if the file cannot be opened or the driver rejects it.
         */
        void loadNetwork(const std::string &rpkPath);

        /**
         * @brief Sets the part of the sensor that feeds the network (full-sensor coordinates).
         *
         * The region is squashed to the square network input, so with the full sensor
         * (0, 0, SENSOR_W, SENSOR_H) x and y have different scales.
         * @param x Left edge, sensor pixels.
         * @param y Top edge, sensor pixels.
         * @param w Width, sensor pixels.
         * @param h Height, sensor pixels.
         * @throws std::runtime_error if the driver rejects the region.
         */
        void setInferenceRoi(unsigned x, unsigned y, unsigned w, unsigned h);

        /// @return Path of the opened sub-device, e.g. /dev/v4l-subdev2.
        const std::string &devicePath() const { return path_; }

    private:
        int fd_ = -1;      ///< File descriptor of the sub-device, -1 if not open.
        std::string path_; ///< Path of the sub-device.
    };
} // namespace imx500
