#pragma once

#include <cstdint>
#include <cstdio>

/**
 * @file frame_timer.hpp
 * @brief Low-overhead timing of the per-frame processing, based on the ARMv8 generic timer.
 *
 * The functions read the virtual counter of the Cortex-A76 (Raspberry Pi 5) directly with
 * inline assembly, so they compile only for AArch64. Usage:
 * @code
 * startFrameTimer();
 * // ... work to measure ...
 * endFrameTimer(8); // prints the elapsed time every 8 calls
 * @endcode
 */

namespace imx500
{

    /**
     * @brief Reads the current value of the ARMv8 virtual counter (CNTVCT_EL0).
     *
     * An ISB barrier is executed first, so that the read is not reordered before the
     * instructions that precede it.
     * @return Number of ticks since an arbitrary origin; see readBoardFreq() for the tick rate.
     */
    inline std::uint64_t readBoardTicks() noexcept
    {
        // Variable to store the current hardware tick count
        std::uint64_t ticks = 0;

        // Synchronize the instruction pipeline (ISB) and read the ARMv8 system counter (CNTVCT_EL0) to get the current tick count
        asm volatile("isb; mrs %0, cntvct_el0" : "=r"(ticks));
        return ticks;
    }

    /**
     * @brief Reads the frequency of the ARMv8 system counter (CNTFRQ_EL0).
     * @return Ticks per second (54 MHz on the Raspberry Pi 5).
     */
    inline std::uint64_t readBoardFreq() noexcept
    {
        // Variable to store the hardware timer frequency
        std::uint64_t freq = 0;

        // Read the ARMv8 system counter frequency (CNTFRQ_EL0) to get the ticks per second
        asm volatile("mrs %0, cntfrq_el0" : "=r"(freq));
        return freq;
    }

    /// Implementation details of the frame timer, not meant to be used directly.
    namespace detail
    {
        /// Tick count recorded by startFrameTimer(), read by endFrameTimer().
        inline std::uint64_t frameStartTicks = 0;
    } // namespace detail

    /**
     * @brief Starts the measurement of one frame: stores the current tick count.
     *
     * Not thread-safe: start and end must be called from the same thread (the libcamera callback).
     */
    inline void startFrameTimer() noexcept
    {
        // Record the current tick count right before frame processing begins
        detail::frameStartTicks = readBoardTicks();
    }

    /**
     * @brief Ends the measurement started by startFrameTimer() and prints it periodically.
     * @param printEvery Print the elapsed time (µs and ms) once every @p printEvery calls;
     *                   0 disables printing.
     */
    inline void endFrameTimer(std::uint32_t printEvery = 8) noexcept
    {
        // Read the current tick count immediately after frame processing finishes, before any calculation or printing
        const std::uint64_t endTicks = readBoardTicks();

        // Static variable to count how many frames have been measured
        static std::uint32_t callCount = 0;
        // Constant value to convert ticks to microseconds based on the board frequency
        static const double ticksToUs = 1'000'000.0 / static_cast<double>(readBoardFreq());

        // Calculate the elapsed processing time in microseconds for the current frame
        const double elapsedUs = static_cast<double>(endTicks - detail::frameStartTicks) * ticksToUs;

        // Increment the call count and check if it's time to print the processing time
        if (printEvery > 0 && (++callCount % printEvery == 0))
        {
            // Print the elapsed processing time in microseconds and milliseconds to the console with formatting
            std::printf("[Pi5 Timer] Elaborazione frame: %.2f us (%.4f ms)\n",
                        elapsedUs, elapsedUs / 1000.0);
        }
    }

} // namespace imx500