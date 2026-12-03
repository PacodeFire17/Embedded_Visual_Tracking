#pragma once

#include <string>

/**
 * @file servo.hpp
 * @brief One servo axis driven by the Pi 5 hardware PWM through sysfs (/sys/class/pwm).
 *
 * Every command to the servos goes through this class, which enforces the calibrated limits
 * and a maximum step per command. The PWM is disabled when the object is destroyed.
 */

namespace tracking
{
    /// Calibration and safety parameters of one axis.
    struct ServoConfig
    {
        int chip;      ///< N in /sys/class/pwm/pwmchipN.
        int channel;   ///< PWM channel (GPIO 12 -> 0, GPIO 13 -> 1 with dtoverlay=pwm-2chan).
        int minUs;     ///< Lowest pulse width allowed, µs.
        int maxUs;     ///< Highest pulse width allowed, µs.
        int centerUs;  ///< Pulse width with the camera looking straight ahead, µs.
        bool invert;   ///< True if more µs moves the view towards -x (pan) or -y (tilt).
        int maxStepUs; ///< Largest change allowed in a single command, µs (slew limit).
    };

    /**
     * @brief One pan or tilt axis: a hobby servo on a hardware PWM channel (50 Hz).
     *
     * Not copyable: it owns the PWM channel. All positions are pulse widths in µs.
     */
    class ServoAxis
    {
    public:
        /**
         * @brief Exports the PWM channel, sets 50 Hz, moves to centerUs and enables the output.
         * @param cfg Calibration of the axis.
         * @throws std::invalid_argument if the limits in @p cfg are inconsistent.
         * @throws std::runtime_error if sysfs cannot be written (run with sudo).
         */
        explicit ServoAxis(const ServoConfig &cfg);
        /// Disables the PWM output (the servo stops holding its position).
        ~ServoAxis();
        ServoAxis(const ServoAxis &) = delete;
        ServoAxis &operator=(const ServoAxis &) = delete;

        /**
         * @brief Moves the axis by deltaUs in IMAGE direction: > 0 means "move the view
         *        towards +x (right)" for pan and "towards +y (down)" for tilt.
         *        invert, the slew limit and the min/max clamp are applied here.
         * @param deltaUs Requested change of pulse width, µs (usually from tracking::pCorrection()).
         * @throws std::runtime_error if the new duty cycle cannot be written.
         */
        void moveBy(float deltaUs);

        /// @return Current pulse width, µs.
        int positionUs() const { return us_; }
        /// @return True if the axis sits on minUs or maxUs.
        bool atLimit() const { return us_ == cfg_.minUs || us_ == cfg_.maxUs; }

    private:
        /**
         * @brief Clamps @p us to [minUs, maxUs], writes it as duty cycle and stores it in us_.
         * @param us Pulse width, µs.
         * @throws std::runtime_error if sysfs cannot be written.
         */
        void writeUs(int us);

        ServoConfig cfg_; ///< Calibration of the axis.
        std::string dir_; ///< /sys/class/pwm/pwmchipN/pwmM
        int us_;          ///< Last pulse width written, µs.
    };
} // namespace tracking
