#include "qrcodedet.h"
#include "lib/debug.h"

QRCodeDet::~QRCodeDet ()
{
    if (detThread.joinable ())
        {
            detThread.join ();
        }
}

const std::vector<cv::Point2f> QRCodeDet::detectSync (const cv::Mat img)
{
    std::vector<cv::Point2f> points;
    if (img.empty ())
        {
            bratlogger.log("QRCodeDetSync: image empty.");
            return points;
        }
    bool r = false;
    r = qrDetector.detect (img, points);
    if (!r)
        {
            points.clear ();
            return points;
        }
    return points;
}

void QRCodeDet::detectAsync (const cv::Mat img)
{
    if (img.empty ())
        {
            bratlogger.log("QRCodeDetASync: image empty.");
            return;
        }
    if (isDetecting)
        return;
    if (detThread.joinable ())
        {
            detThread.join ();
        }
    detThread = std::thread (
        [&] (const cv::Mat imgThr) {
            isDetecting = true;
            auto pts = detectSync (imgThr);
            if ((pts.size () > 0) && (onDetected))
                {
                    onDetected (pts);
                }
            isDetecting = false;
        },
        img);
}
