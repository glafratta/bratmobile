#pragma once

#include "libcam2opencv.h"
#include "qrcodedet.h"
#include <cmath>
#include <libcamera/libcamera/camera_manager.h>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <vector>

/**
 * @brief Camera settings for targetloc
 */
struct TargetLocSettings
{
    /** 
     * @brief Camera width in pixels
     */
    int width = 1280;

    /**
     * @brief Camera height in pixels
     */
    int height = 800;

    /**
     * @brief Camera field of view in rad.
     */
    float fieldOfView = 79 / 180.0 * M_PI;

    /**
     * @brief Factor mapping from QR code size to distance.
     * Distance is inferred from the height of the QR code.
     * QR code height must be 10cm (see the QR code PDF).
     */
    float QRcodeYsize2distance = 0.11;
};

/**
 * @brief Detects a QR code and calls a callback with its angle and distance.
 */
class TargetLoc
{
  public:
    TargetLoc () = default;

    /**
     * @brief Callback interface which reports a new target location.
     * @param r Distance to target (inferred from the height of the QR code)
     * @param phi Direction of the target in rad.
     */
    using DetectionEvent
        = std::function<void (const float r, const float phi)>;

    /**
     * @brief Registers a QR code detection callback.
     * 
     * @param de The DetectionEvent delivering distance- and target-angle.
     */
    void registerDetectionEvent (DetectionEvent de) { detectionEvent = de; }

    /**
     * @brief Starts the camera
     * 
     * @param settings The camera settings which as resolution.
     */
    void start (TargetLocSettings settings = TargetLocSettings ());

    /**
     * @brief Stops the camera
     */
    void stop ();

    /**
     * @brief Debug getter of the current camera image.
     * For debugging purposes we can get the current camera
     * image.
     */
    const cv::Mat getCurrentCameraImage ()
    {
        std::lock_guard<std::mutex> guard (image_mutex);
        return current;
    }

    /**
     * @brief Debug getter of the countour around the detected QR code.
     * Use only for debugging.
     */
    const std::vector<cv::Point> getQRcodeContour ()
    {
        std::lock_guard<std::mutex> guard (contour_mutex);
        if (contoursRingbuffer.size () > 0)
        {
            std::vector<cv::Point> p;
            for (auto const &v : contoursRingbuffer[0])
            {
                p.push_back ({ (int)v.x, (int)v.y });
            }
            return p;
        }
        return std::vector<cv::Point> ();
    }

  private:
    // current camera image
    cv::Mat current;

    // Callback when a target has been detected
    void onTargetDetected (const std::vector<cv::Point2f> &contour);

    // Helper which maps libcamera to openCV
    Libcam2OpenCV camera;

    // Cameramanager for both cameras
    libcamera::CameraManager cm;

    // callback from libcamera with an image
    void updateImage (const cv::Mat &l);

    // keeping image data stable while processing
    std::mutex image_mutex;
    std::mutex contour_mutex;

    // ringbuffer of countours to check if they are consistently det
    std::deque<std::vector<cv::Point2f> > contoursRingbuffer;

    // Detection Callback
    DetectionEvent detectionEvent;

    // Cartesian distance between two points
    float point2point (cv::Point2f a, cv::Point2f b)
    {
        const float dx = a.x - b.x;
        const float dy = a.y - b.y;
        return sqrt (dx * dx + dy * dy);
    }

    // Max error in pixels between consecutive contours
    const float maxContourPixelErrorBetweenDetectionContours = 10;

    // Size of ringbuffer
    const int ringBufferSize = 3;

    QRCodeDet qrcodedet;

    TargetLocSettings targetLocSettings;
};
