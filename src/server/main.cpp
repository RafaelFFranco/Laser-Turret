
#include <iostream>
#include <opencv2/opencv.hpp>
#include <fstream>
#include <chrono>

#ifdef _WIN32
  #include <windows.h>
#else
  #include <fcntl.h>
  #include <termios.h>
  #include <unistd.h>
#endif

    
const double PI = 3.14159265358979323846;
const float INPUT_WIDTH = 640.0;
const float INPUT_HEIGHT = 640.0;
const float SCORE_THRESHOLD = 0.5;
const float NMS_THRESHOLD = 0.5;
const float CONFIDENCE_THRESHOLD = 0.5;
const int STEPS_PER_REVOLUTION = 4096;
const double CAMERA_WIDTH = 240;
const double CAMERA_HEIGHT = 160; 
const int FX = 1371;
const int FY = 1371;
struct Detection{
    int class_id;
    float confidence;
    cv::Rect box;
};

void load_net(cv::dnn::Net & net) {
    // model
    auto result = cv::dnn::readNet("/Users/rafaelfranco/Documents/Repositorys/Laser-Turret/src/server/yolov5s.onnx");
    std::cout << "Running on CPU/n";
    result.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
    result.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    net = result;
}

std::vector<std::string> load_class_list()
{
    std::vector<std::string> class_list;
    std::ifstream ifs("/Users/rafaelfranco/Documents/Repositorys/Laser-Turret/src/server/labels.txt");
    std::string line;
    while (getline(ifs, line))
    {
        class_list.push_back(line);
    }
    return class_list;
}

cv::Mat format_yolov5(const cv::Mat &source) {
    int col = source.cols;
    int row = source.rows;
    int _max = MAX(col, row);
    cv::Mat result = cv::Mat::zeros(_max, _max, CV_8UC3);
    source.copyTo(result(cv::Rect(0, 0, col, row)));
    return result;
}

std::vector<int> getStepValues(const cv::Point &pointA, const cv::Point &pointB, double horizontalFov, double verticalFov, const cv::Size &imageSize) {
    const double CAMERA_HFOV = 160.0; // estimativa: ajuste para câmera
    double focal = imageSize.width / (2 * std::tan(CAMERA_HFOV * PI / 360.0));

    double angleX = std::atan((pointB.x - pointA.x) / focal) * 180.0 / PI;
    double angleY = std::atan((pointB.y - pointA.y) / focal) * 180.0 / PI;

    int stepX = std::round(angleX * STEPS_PER_REVOLUTION / 360.0);
    int stepY = std::round(angleY * STEPS_PER_REVOLUTION / 360.0);

    return {stepX, stepY};
}

std::vector<double> getFovValues(){
    double horizontalFov = 2 * std::atan(CAMERA_WIDTH / (2 * FX)) * 180.0 / PI;
    double verticalFov = 2 * std::atan(CAMERA_HEIGHT / (2 * FY)) * 180.0 / PI;
    return {horizontalFov, verticalFov};
}

void sendStepsToArduino(std::vector<int> &steps, std::ofstream &serial) {
    static std::chrono::steady_clock::time_point ultimo;
    auto agora = std::chrono::steady_clock::now();
    if (agora - ultimo < std::chrono::seconds(1)) return; // ainda não passou 1 s
    ultimo = agora;

    std::cout << "Enviando: " << steps[0] << "," << steps[1] << std::endl;
    serial << steps[0] << "," << steps[1] << "\n" << std::flush;
}

void detection(cv::Mat & image, cv::dnn::Net & net, std::vector<Detection> & output, const std::vector<std::string> &className, std::ofstream &serial)
{
    cv::Point2f center;
    center.x = image.size().width / 2;
    center.y = image.size().height / 2;

    cv::Mat blob;
    // Format the input image to fit the model input requirements

    auto input_image = format_yolov5(image);

    // Convert the image into a blob and set it as input to the network
    cv::dnn::blobFromImage(input_image, blob, 1. / 255., cv::Size(INPUT_WIDTH, INPUT_HEIGHT), cv::Scalar(), true, false);
    net.setInput(blob);

    std::vector<cv::Mat> outputs;
    net.forward(outputs, net.getUnconnectedOutLayersNames());

    // Scaling factors to map the bounding boxes back to original image size
    float x_factor = input_image.cols / INPUT_WIDTH;
    float y_factor = input_image.rows / INPUT_HEIGHT;
    float *data = (float *)outputs[0].data;
    const int dimensions = 85;
    const int rows = 25200;
    std::vector<int> class_ids;     // Stores class IDs of detections
    std::vector<float> confidences; // Stores confidence scores of detections
    std::vector<cv::Rect> boxes;    // Stores bounding boxes

    // Loop through all the rows to process predictions
    for (int i = 0; i < rows; ++i) {
        // Get the confidence of the current detection
        float confidence = data[4];
        // Process only detections with confidence above the threshold
        if (confidence >= CONFIDENCE_THRESHOLD) {
            // Get class scores and find the class with the highest score
            float *classes_scores = data + 5;
            cv::Mat scores(1, className.size(), CV_32FC1, classes_scores);
            cv::Point class_id;
            double max_class_score;
            minMaxLoc(scores, 0, &max_class_score, 0, &class_id);
            // If the class score is above the threshold, store the detection
            if (max_class_score > SCORE_THRESHOLD) {
                confidences.push_back(confidence);
                class_ids.push_back(class_id.x);
                // Calculate the bounding box coordinates
                float x = data[0];
                float y = data[1];
                float w = data[2];
                float h = data[3];
                int left = int((x - 0.5 * w) * x_factor);
                int top = int((y - 0.5 * h) * y_factor);
                int width = int(w * x_factor);
                int height = int(h * y_factor);
                boxes.push_back(cv::Rect(left, top, width, height));
            }
        }
        data += 85;
    }
    // Apply Non-Maximum Suppression
    std::vector<int> nms_result;
    cv::dnn::NMSBoxes(boxes, confidences, SCORE_THRESHOLD, NMS_THRESHOLD, nms_result);

    std::vector<int> steps;
    std::vector<double> fovValues = getFovValues();

    // Draw the NMS filtered boxes and push results to output
    for (int i = 0; i < nms_result.size(); i++) {
        int idx = nms_result[i];
        // Only push the filtered detections
        Detection result;
        result.class_id = class_ids[idx];
        result.confidence = confidences[idx];
        result.box = boxes[idx];
        output.push_back(result);
        // Draw the final NMS bounding box and label
        cv::rectangle(image, boxes[idx], cv::Scalar(0, 255, 0), 3);
        std::string label = className[class_ids[idx]];
        cv::putText(image, label, cv::Point(boxes[idx].x, boxes[idx].y - 5), cv::FONT_HERSHEY_SIMPLEX, 2, cv::Scalar(255, 255, 255), 2);

        cv::Point alvo(boxes[idx].x + boxes[idx].width / 2,
                       boxes[idx].y + boxes[idx].height / 2);
        steps = getStepValues(center, alvo, fovValues[0], fovValues[1], image.size());
        sendStepsToArduino(steps, serial);
    }
}

void mouse_callback(int event, int x, int y, int flags, void* userdata) {
    if (event == cv::EVENT_LBUTTONDOWN) {
        std::cout << "Mouse clicked at: (" << x << ", " << y << ")" << std::endl;
    }
}

int main(int, char **){
    std::ofstream serial("/dev/cu.usbserial-130");
    std::system("stty -f /dev/cu.usbserial-130 115200 cs8 -parenb -cstopb");

    if (!serial) return 0;

    std::vector<std::string> class_list = load_class_list();

    cv::VideoCapture cap(0);
    cv::Mat img;

    cv::dnn::Net net;
    load_net(net);

    std::vector<Detection> output;

    while(true){
        cap.read(img);
        detection(img, net, output, class_list, serial);
        cv::setMouseCallback("Output", mouse_callback, nullptr);
        line(img, cv::Point(0, 0), cv::Point(399, 399), cv::Scalar(0, 255, 0), 2);
        
        cv::drawMarker(img, cv::Point(img.cols / 2, img.rows / 2),
                       cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 40, 2);
        cv::imshow("Output", img);
        cv::waitKey(1);
    }

    return 0;
}
