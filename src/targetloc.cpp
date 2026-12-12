#include "targetloc.h"
#include "lib/debug.h"
#include <cmath>
#include <libcamera/libcamera/camera_manager.h>
#include <opencv2/core/types.hpp>

void TargetLoc::start (TargetLocSettings settings)
{
    targetLocSettings = settings;
    cm.start ();

    camera.registerCallback (
        [&] (const cv::Mat &left, const libcamera::ControlList &) {
            updateImage (left);
        });

    qrcodedet.registerDetCallback (
        [&] (const std::vector<cv::Point2f> &coords) {
            onTargetDetected (coords);
        });

    // The common settings
    Libcam2OpenCVSettings libcam2OpenCVSettings;
    libcam2OpenCVSettings.width = targetLocSettings.width;
    libcam2OpenCVSettings.height = targetLocSettings.height;
    libcam2OpenCVSettings.cameraIndex = 0;
    camera.start (cm, libcam2OpenCVSettings);
}

void TargetLoc::stop ()
{
    camera.stop ();
    cm.stop ();
}

void TargetLoc::updateImage (const cv::Mat &l)
{
    image_mutex.lock ();
    current = l;
    image_mutex.unlock ();
    qrcodedet.detectAsync (l);
}

// here it's where it's getting interesting!
void TargetLoc::onTargetDetected (const std::vector<cv::Point2f> &contour)
{
    std::lock_guard<std::mutex> guard (contour_mutex);
    // We put the detection contours into a double ended queue of ringbuffersize
    // and check if all the detection points are within an error margin
    // of maxContourPixelErrorBetweenDetectionContours.
    contoursRingbuffer.push_front (contour);
    if (contoursRingbuffer.size () < (unsigned long)ringBufferSize)
    {
        return;
    }
    contoursRingbuffer.pop_back ();
    for (int i = 1; i < ringBufferSize; i++)
    {
        std::vector<cv::Point2f> contour1 = contoursRingbuffer[i - 1];
        std::vector<cv::Point2f> contour2 = contoursRingbuffer[i];
        for (unsigned long int j = 0;
             (j < contour1.size ()) && (j < contour2.size ()); j++)
        {
            if (point2point (contour1[j], contour2[j])
                > maxContourPixelErrorBetweenDetectionContours)
            {
                bratlogger.log ("Targetloc: Contour discarded.");
                return;
            }
        }
    }

    int i = 0;
    float avgX = 0;
    float minX = 1;
    float maxX = 0;
    float minY = 1;
    float maxY = 0;
    for (auto &c : contour)
    {
        const float x = c.x / targetLocSettings.width;
        const float y = c.x / targetLocSettings.height;
        avgX = avgX + x;
        i++;
        if (x > maxX)
            maxX = x;
        if (x < minX)
            minX = x;
        if (y > maxY)
            maxY = y;
        if (y < minY)
            minY = y;
    }
    avgX = (avgX / (float)i) - 0.5;
    const float phi = -atan (avgX * 2 * tan (targetLocSettings.fieldOfView / 2));
    float r = 1E38;
    if (maxY != minY)
    {
        r = targetLocSettings.QRcodeYsize2distance / (maxY - minY);
    }
    // printf ("avgX = %f, phi=%f, minX=%f, maxX=%f, minY=%f, maxY=%f, r = %f\n",
    //        avgX, phi, minX, maxX, minY, maxY, r);

    // callback!
    if (detectionEvent)
    {
        detectionEvent (r, phi);
    }
}
