/*
 * video.cpp
 *
 *  Created on: 7 janv. 2021
 *      Author: kerhoas
 *
 * Topics ROS2 :
 *   Reçu   /camera/display_mode       std_msgs/Int32         0 = caméra classique, 1 = caméra barycentre
 *   Publié /camera/src_frame          sensor_msgs/Image      image brute        (si mode 0)
 *   Publié /camera/barycentre_frame   sensor_msgs/Image      image + barycentre (si mode 1)
 *   Publié /camera/barycentre_position geometry_msgs/Point  (x, y) en pixels, (-1, -1) si rien (toujours)
 */

#include "video.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/int32.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "cv_bridge/cv_bridge.h"   // ROS2 Humble : cv_bridge.h (cv_bridge.hpp n'existe qu'à partir de Iron)

using namespace cv;
using namespace std;

void RedDetect(Mat &);
void Sharpen(Mat);

// Modes d'affichage demandés par l'IHM
#define CAM_CLASSIQUE  0
#define CAM_BARYCENTRE 1

// Fenêtres imshow sur la Raspberry : 0 = désactivées (beaucoup moins de retard,
// surtout via ssh -X), 1 = activées pour déboguer la détection.
// Les images restent visibles sur l'IHM du PC dans les deux cas.
#define AFFICHAGE_LOCAL 0

// Image envoyée à l'IHM : 1 image sur IMAGE_IHM_1_SUR (~230 Ko chacune en brut).
// La position du barycentre, elle, est publiée à CHAQUE image (tracking).
// 1 = toutes les images, 2 = une sur deux, ...
#define IMAGE_IHM_1_SUR 2

Point objectPos = Point(-1, -1);

// Mode courant, modifié par le callback de camera/display_mode
static int display_mode = CAM_CLASSIQUE;

// Le node et les publishers sont créés dans DisplayVideo(), donc APRÈS rclcpp::init()
// (un node global construit avant main() fait planter le programme).
static rclcpp::Node::SharedPtr node;
static rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_src;
static rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_bary;
static rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr pub_pos;
static rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_mode;

//====================================================================
//                                 SendBarycentre
//             Publie la position (x, y) du barycentre en pixels
//             (-1, -1) si aucun objet rouge n'est détecté
//====================================================================
void SendBarycentre(Point barycentre)
{
    geometry_msgs::msg::Point msg;
    msg.x = barycentre.x;
    msg.y = barycentre.y;
    msg.z = 0.0;

    pub_pos->publish(msg);
}

//====================================================================
//                                 SendImage
//             Publie une image bgr8 sur le publisher donné
//====================================================================
void SendImage(rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub, const Mat &img)
{
    std_msgs::msg::Header header;
    header.stamp = node->now();
    header.frame_id = "camera";
    auto msg = cv_bridge::CvImage(header, "bgr8", img).toImageMsg();
    pub->publish(*msg);
}

//====================================================================
//                                 ModeCallback
//             Choix du flux envoyé, demandé par l'IHM
//====================================================================
void ModeCallback(const std_msgs::msg::Int32::SharedPtr msg)
{
    if (msg->data == CAM_CLASSIQUE || msg->data == CAM_BARYCENTRE)
    {
        display_mode = msg->data;
        RCLCPP_INFO(node->get_logger(), "Mode caméra : %s",
                    display_mode == CAM_CLASSIQUE ? "classique" : "barycentre");
    }
    else
    {
        RCLCPP_WARN(node->get_logger(), "Mode caméra inconnu : %d", msg->data);
    }
}

//====================================================================
int DisplayVideo()
{
    // Images / position : best effort (on préfère perdre une image que prendre du retard)
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();

    // Mode : reliable + transient_local --> si l'IHM a été lancée AVANT tsi,
    // on reçoit quand même le dernier mode qu'elle a publié
    auto qos_mode = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();

    node     = rclcpp::Node::make_shared("RPI_Node");
    pub_src  = node->create_publisher<sensor_msgs::msg::Image>("/camera/src_frame", qos);
    pub_bary = node->create_publisher<sensor_msgs::msg::Image>("/camera/barycentre_frame", qos);
    pub_pos  = node->create_publisher<geometry_msgs::msg::Point>("/camera/barycentre_position", qos);
    sub_mode = node->create_subscription<std_msgs::msg::Int32>("/camera/display_mode", qos_mode, ModeCallback);

    VideoCapture capture;
    Mat frame, frame_src;

    if (!capture.open("/dev/video0"))
    {
        cout << "!!! Impossible d'ouvrir /dev/video0 !!!" << endl;
        return -1;
    }

    capture.set(CAP_PROP_FRAME_WIDTH, 320);
    capture.set(CAP_PROP_FRAME_HEIGHT, 240);
    // Une seule image en file : read() rend la plus récente, pas une image
    // vieille de plusieurs périodes (le buffer V4L2 par défaut en garde ~4)
    capture.set(CAP_PROP_BUFFERSIZE, 1);

    while (rclcpp::ok())
    {
        // Traite les messages reçus (changement de mode)
        rclcpp::spin_some(node);

        capture.read(frame);

        if (frame.empty())
        {
            printf(" --(!) No captured frame -- Break!\n");
            break;
        }

#if AFFICHAGE_LOCAL
        imshow("capture", frame);
#endif

        // Copie de l'image brute AVANT que RedDetect dessine dedans
        if (display_mode == CAM_CLASSIQUE)
        {
            frame_src = frame.clone();
        }

        // La détection tourne toujours : la position sert au tracking.
        // Elle est publiée tout de suite, avant l'image (plus lourde) et l'affichage.
        RedDetect(frame);                       // dessine le barycentre DANS frame
        SendBarycentre(objectPos);
        //Sharpen(frame);

        // Publication du flux choisi par l'IHM (1 image sur IMAGE_IHM_1_SUR)
        static int compteur_image = 0;
        if (++compteur_image >= IMAGE_IHM_1_SUR)
        {
            compteur_image = 0;
            if (display_mode == CAM_CLASSIQUE)
            {
                SendImage(pub_src, frame_src);
            }
            else
            {
                SendImage(pub_bary, frame);
            }
        }

#if AFFICHAGE_LOCAL
        int c = waitKey(1);
        if ((char)c == 'c') { break; }
#endif
    }

    return 0;
}

//====================================================================
void RedDetect(Mat &frame)
{
    Mat frame_hsv;

    // CONVERSION BGR --> HSV
    cvtColor(frame, frame_hsv, COLOR_BGR2HSV);
#if AFFICHAGE_LOCAL
    imshow("Capture - hsv", frame_hsv);
#endif

    // DETECTION DU ROUGE : la teinte du rouge est à cheval sur 0 et 179,
    // il faut donc deux plages, combinées avec un OU.
    Mat mask_bas, mask_haut, frame_gray;
    inRange(frame_hsv, Scalar(0,   100, 100), Scalar(10,  255, 255), mask_bas);
    inRange(frame_hsv, Scalar(160, 100, 100), Scalar(179, 255, 255), mask_haut);
    bitwise_or(mask_bas, mask_haut, frame_gray);

#if AFFICHAGE_LOCAL
    imshow("Capture - N&B", frame_gray);
#endif

    // RECHERCHE DU BARYCENTRE
    long sommeX = 0, sommeY = 0;
    int nbPixels = 0;

    for (int i = 0; i < frame_gray.rows; ++i)
    {
        const uchar *ligne = frame_gray.ptr<uchar>(i);
        for (int j = 0; j < frame_gray.cols; ++j)
        {
            if (ligne[j] == 255)
            {
                sommeX += j;
                sommeY += i;
                nbPixels++;
            }
        }
    }

    // Seuil minimal pour ignorer le bruit (quelques pixels isolés)
    if (nbPixels > 50)
    {
        objectPos.x = sommeX / nbPixels;
        objectPos.y = sommeY / nbPixels;

        ellipse(frame, objectPos, Size(10, 10), 0, 0, 360, Scalar(0, 255, 0), 2, 8);
        putText(frame,
                "(" + to_string(objectPos.x) + "," + to_string(objectPos.y) + ")",
                objectPos + Point(12, -12),
                FONT_HERSHEY_SIMPLEX, 0.4, Scalar(0, 255, 0), 1);
    }
    else
    {
        objectPos = Point(-1, -1);
    }

#if AFFICHAGE_LOCAL
    imshow("Capture - Red Detection", frame);
#endif
}

//====================================================================
//                                 Sharpen
//             Image + contrastée
//             sharpened_pixel = 5*current - left - right - up - down;
//====================================================================
void Sharpen(Mat myImage)
{
    CV_Assert(myImage.depth() == CV_8U);  // accept only uchar images

    Mat Result;
    Result.create(myImage.size(), myImage.type());
    const int nChannels = myImage.channels();

    for (int j = 1; j < myImage.rows - 1; ++j)
    {
        const uchar *previous = myImage.ptr<uchar>(j - 1);
        const uchar *current  = myImage.ptr<uchar>(j);
        const uchar *next     = myImage.ptr<uchar>(j + 1);
        uchar *output         = Result.ptr<uchar>(j);

        for (int i = nChannels; i < nChannels * (myImage.cols - 1); ++i)
        {
            output[i] = saturate_cast<uchar>(5 * current[i]
                                             - current[i - nChannels]
                                             - current[i + nChannels]
                                             - previous[i]
                                             - next[i]);
        }
    }

    // Bords non traités mis à 0
    Result.row(0).setTo(Scalar(0));
    Result.row(Result.rows - 1).setTo(Scalar(0));
    Result.col(0).setTo(Scalar(0));
    Result.col(Result.cols - 1).setTo(Scalar(0));

    imshow("Sharpen", Result);
}
