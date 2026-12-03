#pragma once

#include <cstdint>
#include <libcamera/libcamera.h>
#include <vector>

#include "model_spec.hpp"

/**
 * @file detection_imx500.hpp
 * @brief Configuration constants and data structures for the IMX500 AI camera and object detection.
 */

namespace imx500
{
    /** @name Metadata Layout Constants */
    ///@{
    /// Maximum number of output tensors in CnnOutputTensorInfo (16, as in libcamera and picamera2).
    constexpr int MAX_TENSOR = 16;
    /// Maximum number of dimensions per tensor (16, as in libcamera and picamera2).
    constexpr int MAX_NUM_DIMENSION = 16;
    ///@}

    /** @name Camera Stream Parameters */
    ///@{
    /// Width of the image stream used by libcamera.
    constexpr int W = 640;
    /// Height of the image stream used by libcamera.
    constexpr int H = 480;
    ///@}

    /** @name Detection Parameters */
    ///@{
    /// Minimum confidence score for a detection to be kept.
    constexpr float SCORE_THRESHOLD = 0.5f;
    /// Directory of the network files (.rpk); the file name comes from the chosen ModelSpec.
    constexpr const char *MODEL_DIR = "/home/raspberry/imx500-models/";
    ///@}

    /** @name IMX500 Sensor Specifications */
    ///@{
    /// Native sensor width of the IMX500.
    constexpr float SENSOR_W = 4056.0f;
    /// Native sensor height of the IMX500.
    constexpr float SENSOR_H = 3040.0f;
    ///@}

    /**
     * @brief Output tensor metadata structure for libcamera.
     * @see https://www.raspberrypi.com/documentation/accessories/ai-camera.html#reference
     */
    struct OutputTensorInfo
    {
        uint32_t tensorDataNum;           ///< Number of data elements in the tensor.
        uint32_t numDimensions;           ///< Number of dimensions of the tensor.
        uint16_t size[MAX_NUM_DIMENSION]; ///< Size of each dimension.
    };

    /**
     * @brief CNN output tensor metadata structure for libcamera.
     * @see https://www.raspberrypi.com/documentation/accessories/ai-camera.html#reference
     */
    struct CnnOutputTensorInfo
    {
        char networkName[64];              ///< Name of the neural network model.
        uint32_t numTensors;               ///< Number of output tensors.
        OutputTensorInfo info[MAX_TENSOR]; ///< Metadata for each output tensor.
        uint8_t frameCount;                ///< Frame counter (last field of libcamera's exported struct).
    };
    // Same layout as picamera2's CnnOutputTensorInfoExported: 64 + 4 + 16 * 40 + 1 bytes, padded to 712
    static_assert(sizeof(CnnOutputTensorInfo) == 712, "CnnOutputTensorInfo does not match libcamera's layout");
    
    
    /**
     * @brief High-level representation of a single detected object.
     */
    struct Detection
    {
        int cls;     ///< Class index of the detected object (COCO-80, 0 = person).
        float score; ///< Confidence score of the detection (>= SCORE_THRESHOLD).
        float x;     ///< X coordinate of the bounding box top-left corner, px in the W x H frame.
        float y;     ///< Y coordinate of the bounding box top-left corner, px in the W x H frame.
        float w;     ///< Width of the bounding box.
        float h;     ///< Height of the bounding box.
        float cx;    ///< X coordinate of the center of the bounding box.
        float cy;    ///< Y coordinate of the center of the bounding box.
        float errX;  ///< Horizontal error (distance) between the image center and the bounding box center.
        float errY;  ///< Vertical error (distance) between the image center and the bounding box center.
    };

    /**
     * @brief Signal handler to gracefully handle termination signals (SIGINT, SIGTERM).
     * @param signum Signal number received.
     */
    void signalHandler(int signum);

    /**
     * @brief Parses CNN output metadata from libcamera and extracts detections.
     * @param metadata ControlList containing camera frame metadata.
     * @param model    The model specification to use for parsing.
     * @return Vector of parsed Detection objects.
     */
    std::vector<Detection> parseDetections(const libcamera::ControlList &metadata, const ModelSpec &model);

} // namespace imx500
