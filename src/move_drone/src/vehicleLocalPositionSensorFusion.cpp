#include <chrono>
#include <memory>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp" // Filtrelenmiş veriyi basmak için

// OpenCV Kütüphaneleri
#include <opencv2/opencv.hpp>
#include <opencv2/video/tracking.hpp>

using namespace std::chrono_literals;

class SensorFusionNode : public rclcpp::Node
{
public:
  SensorFusionNode() : Node("sensor_fusion_node")
  {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Filtrelenmiş Pose yayıncısı
    fused_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/fused/tag_pose", 10);

    // 1. OpenCV Kalman Filtresini Kurulum Fonksiyonu
    initKalmanFilter();
    last_time_ = this->get_clock()->now();

    // 2. Zamanlayıcı (Drone kontrolü için 500ms çok yavaştır, 50ms (20Hz) idealdir)
    timer_ = this->create_wall_timer(
      50ms, std::bind(&SensorFusionNode::calculate_pose, this));
  }

private:
  void initKalmanFilter()
  {
    // State (Durum) Vektörü: 14 Boyut [x, y, z, qx, qy, qz, qw, vx, vy, vz, vqx, vqy, vqz, vqw]
    // Measurement (Ölçüm) Vektörü: 7 Boyut [x, y, z, qx, qy, qz, qw]
    int stateSize = 14;
    int measSize = 7;
    int contrSize = 0; // Kontrol girişi yok

    kf_ = cv::KalmanFilter(stateSize, measSize, contrSize, CV_64F);

    // Transition Matrix (A) -> x_k = x_{k-1} + v_{k-1} * dt
    cv::setIdentity(kf_.transitionMatrix);
    // Hızların konuma etkisi (dt değerlerini döngü içinde güncelleyeceğiz)

    // Measurement Matrix (H) -> Sensör sadece ilk 7 değeri (konumları) okuyor
    kf_.measurementMatrix = cv::Mat::zeros(measSize, stateSize, CV_64F);
    for(int i = 0; i < measSize; i++) {
        kf_.measurementMatrix.at<double>(i, i) = 1.0;
    }

    // Process Noise (Q) -> Modele/Fizik kurallarına olan güven. 
    // Değeri artırırsan filtre daha hareketli olur.
    cv::setIdentity(kf_.processNoiseCov, cv::Scalar::all(1e-4));
    
    // Measurement Noise (R) -> AprilTag'e olan güven. 
    // Tag çok zıplıyorsa bu değeri artır (örn: 1e-1).
    cv::setIdentity(kf_.measurementNoiseCov, cv::Scalar::all(1e-2));

    // Error Covariance (P)
    cv::setIdentity(kf_.errorCovPost, cv::Scalar::all(1));

    // Başlangıç State Değerleri
    cv::setIdentity(kf_.statePost, cv::Scalar::all(0));
    kf_.statePost.at<double>(6) = 1.0; // Quaternion 'w' değeri 1 ile başlamalıdır (Düz duruş)

    is_kf_initialized_ = false;
  }

  void calculate_pose()
  {
    // Gerçek zaman farkını (dt) hesapla
    auto current_time = this->get_clock()->now();
    double dt = (current_time - last_time_).seconds();
    last_time_ = current_time;

    // A Matrisindeki dt değerlerini güncelle
    for(int i = 0; i < 7; i++) {
        kf_.transitionMatrix.at<double>(i, i+7) = dt;
    }

    // 1. ADIM: PREDICT (Geleceği Tahmin Et)
    kf_.predict();

    geometry_msgs::msg::TransformStamped t;

    try {
      t = tf_buffer_->lookupTransform("camera_link", "base_tag", tf2::TimePointZero);
      
      // 2. ADIM: MEASUREMENT (Ölçümü Al)
      cv::Mat measurement = cv::Mat::zeros(7, 1, CV_64F);
      measurement.at<double>(0) = t.transform.translation.x;
      measurement.at<double>(1) = t.transform.translation.y;
      measurement.at<double>(2) = t.transform.translation.z;
      measurement.at<double>(3) = t.transform.rotation.x;
      measurement.at<double>(4) = t.transform.rotation.y;
      measurement.at<double>(5) = t.transform.rotation.z;
      measurement.at<double>(6) = t.transform.rotation.w;

      // İlk veri geldiğinde filtreyi doğrudan bu konuma zıplat
      if (!is_kf_initialized_) {
          kf_.statePost.rowRange(0, 7) = measurement.clone();
          is_kf_initialized_ = true;
      }

      // 3. ADIM: CORRECT (Tahmini Ölçümle Düzelt)
      kf_.correct(measurement);

    } catch (const tf2::TransformException & ex) {
      // Ölçüm yoksa (Tag kameradan çıktıysa), hiçbir şey yapma. 
      // Filtre sadece Predict ile "coasting" yapmaya devam eder.
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                           "Tag gozukmuyor, son hizla tahmin ediliyor...");
    }

    if (is_kf_initialized_) {
        // 4. Sonuçları Çek
        double f_x = kf_.statePost.at<double>(0);
        double f_y = kf_.statePost.at<double>(1);
        double f_z = kf_.statePost.at<double>(2);
        double f_qx = kf_.statePost.at<double>(3);
        double f_qy = kf_.statePost.at<double>(4);
        double f_qz = kf_.statePost.at<double>(5);
        double f_qw = kf_.statePost.at<double>(6);

        // 5. KRİTİK: Quaternion Normalizasyonu
        // Lineer bir filtre rotasyonları bozabilir, birim uzunluğa (magnitude=1) zorla!
        tf2::Quaternion q(f_qx, f_qy, f_qz, f_qw);
        q.normalize();

        // Bozulan State'i normalize edilmiş haliyle düzelt
        kf_.statePost.at<double>(3) = q.x();
        kf_.statePost.at<double>(4) = q.y();
        kf_.statePost.at<double>(5) = q.z();
        kf_.statePost.at<double>(6) = q.w();

        // 6. Temizlenmiş Veriyi PoseStamped Olarak Yayınla
        geometry_msgs::msg::PoseStamped msg;
        msg.header.stamp = current_time;
        msg.header.frame_id = "camera_link";
        
        msg.pose.position.x = f_x;
        msg.pose.position.y = f_y;
        msg.pose.position.z = f_z;
        msg.pose.orientation.x = q.x();
        msg.pose.orientation.y = q.y();
        msg.pose.orientation.z = q.z();
        msg.pose.orientation.w = q.w();

        fused_pub_->publish(msg);
    }
  }

  cv::KalmanFilter kf_;
  bool is_kf_initialized_;
  rclcpp::Time last_time_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr fused_pub_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SensorFusionNode>());
  rclcpp::shutdown();
  return 0;
}