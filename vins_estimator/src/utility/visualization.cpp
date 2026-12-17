#include "visualization.h"
#include <cmath>
#include <cstdlib>
#include "parameters.h"
#include "output_dir.h"
#include <chrono>
#include "odom_base_vins_tf.h"
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

using namespace Eigen;

static rclcpp::Node* g_node = nullptr;
static std::shared_ptr<tf2_ros::TransformBroadcaster> g_br;
static std::shared_ptr<tf2_ros::StaticTransformBroadcaster> g_static_br;

rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odometry, pub_latest_odometry;
rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path;
rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_relo_path;
rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr pub_point_cloud, pub_margin_cloud;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_key_poses;
rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_relo_relative_pose;
rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_camera_pose;
rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_imu_pose;
rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_camera_pose_visual;
nav_msgs::msg::Path path, relo_path;

rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_keyframe_pose;
rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr pub_keyframe_point;
rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_extrinsic;

rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_delta_v;
rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_delta_p;
rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_delta_t;

rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_match, pub_semantic;

CameraPoseVisualization cameraposevisual(0, 1, 0, 1);
CameraPoseVisualization keyframebasevisual(0.0, 0.0, 1.0, 1.0);
static double           sum_of_path = 0;
static Vector3d         last_path(0.0, 0.0, 0.0);
vector<int>             prev_pcd_id;
double                  pubOdometry_current_time = -1;

// Declare unused extern vars from header (referenced but not used here)
rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose;
rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr pub_cloud, pub_map;
rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_ref_pose, pub_cur_pose;
rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_pose_graph;
int IMAGE_ROW, IMAGE_COL;

void registerPub(rclcpp::Node* node)
{
    g_node = node;
    g_br   = std::make_shared<tf2_ros::TransformBroadcaster>(node);

    pub_latest_odometry   = node->create_publisher<nav_msgs::msg::Odometry>("/vins_estimator/imu_propagate", 5);
    pub_path              = node->create_publisher<nav_msgs::msg::Path>("/vins_estimator/path", 1);
    pub_odometry          = node->create_publisher<nav_msgs::msg::Odometry>("/vins_estimator/odometry", 5);
    pub_key_poses         = node->create_publisher<visualization_msgs::msg::Marker>("/vins_estimator/key_poses", 5);
    pub_camera_pose       = node->create_publisher<geometry_msgs::msg::PoseStamped>("/vins_estimator/camera_pose", 5);
    pub_camera_pose_visual= node->create_publisher<visualization_msgs::msg::MarkerArray>("/vins_estimator/camera_pose_visual", 5);
    pub_extrinsic         = node->create_publisher<nav_msgs::msg::Odometry>("/vins_estimator/extrinsic", 5);
    pub_relo_relative_pose= node->create_publisher<nav_msgs::msg::Odometry>("/vins_estimator/relo_relative_pose", 5);
    pub_match             = node->create_publisher<sensor_msgs::msg::Image>("/vins_estimator/feature_img", 1);
    pub_semantic          = node->create_publisher<sensor_msgs::msg::Image>("/vins_estimator/semantic_mask", 1);
    pub_relo_path         = node->create_publisher<nav_msgs::msg::Path>("/vins_estimator/relocalization_path", 1);
    pub_delta_p           = node->create_publisher<std_msgs::msg::Float64>("/vins_estimator/delta_p", 1);
    pub_delta_v           = node->create_publisher<std_msgs::msg::Float64>("/vins_estimator/delta_v", 1);
    pub_delta_t           = node->create_publisher<std_msgs::msg::Float64>("/vins_estimator/delta_t", 1);
    pub_keyframe_pose     = node->create_publisher<nav_msgs::msg::Odometry>("/vins_estimator/keyframe_pose", 1);
    pub_keyframe_point    = node->create_publisher<sensor_msgs::msg::PointCloud>("/vins_estimator/keyframe_point", 1);
    pub_point_cloud       = node->create_publisher<sensor_msgs::msg::PointCloud>("/vins_estimator/point_cloud", 1);
    pub_margin_cloud      = node->create_publisher<sensor_msgs::msg::PointCloud>("/vins_estimator/history_cloud", 1);
    pub_imu_pose          = node->create_publisher<geometry_msgs::msg::PoseStamped>("/vins_estimator/imu_pose", 5);

    cameraposevisual.setScale(1);
    cameraposevisual.setLineWidth(0.05);
    keyframebasevisual.setScale(0.1);
    keyframebasevisual.setLineWidth(0.01);

    // [SW1-1837] rviz 비교용: body(IMU)에 실 로봇과 같은 의미의 점(vins/base_link=축중심,
    //   vins/base_footprint=바닥 투영)을 정적 자식으로 부착. map→body TF(저주기·hf 공통)를
    //   자동으로 따라가므로 매 프레임 환산 불필요. 사용법은 vio_edie.yaml 주석 참조.
    if (PUB_VINS_FOOTPRINT_TF)
    {
        g_static_br = std::make_shared<tf2_ros::StaticTransformBroadcaster>(node);

        geometry_msgs::msg::TransformStamped ts;
        ts.header.stamp    = node->now();
        ts.header.frame_id = "body";
        ts.child_frame_id  = "vins/base_link";
        // body→축중심 = 휠 extrinsic 그대로 (RIO는 현재 Identity지만 yaml 변경에 자동 추종)
        const Eigen::Quaterniond q_io(RIO);
        ts.transform.translation.x = TIO.x();
        ts.transform.translation.y = TIO.y();
        ts.transform.translation.z = TIO.z();
        ts.transform.rotation.x    = q_io.x();
        ts.transform.rotation.y    = q_io.y();
        ts.transform.rotation.z    = q_io.z();
        ts.transform.rotation.w    = q_io.w();

        geometry_msgs::msg::TransformStamped ts_fp;
        ts_fp.header.stamp    = ts.header.stamp;
        ts_fp.header.frame_id = "vins/base_link";
        ts_fp.child_frame_id  = "vins/base_footprint";
        // URDF base_joint 역방향: base_link는 바퀴축 높이(base_z=wheel_radius 0.04)에 있음
        // (상수는 odom_base_vins_tf.h와 공유 — odom→base_vins 합성과 값이 어긋나면 안 됨)
        ts_fp.transform.translation.z = -vins_tf::kBaseZWheelRadius;
        ts_fp.transform.rotation.w    = 1.0;

        g_static_br->sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{ts, ts_fp});
    }
}

// [docking] body pose → odom→base_vins TransformStamped 생성.
//   합성 수식은 odom_base_vins_tf.h 순수 함수(gtest 대상)에 위임하고,
//   여기서는 메시지 포장만 한다. HF·저주기 두 발행 경로가 공유.
static geometry_msgs::msg::TransformStamped
makeOdomBaseVinsTS(const builtin_interfaces::msg::Time &stamp,
                   const Eigen::Vector3d &P_body, const Eigen::Quaterniond &Q_body)
{
    Eigen::Vector3d    P_bfp;
    Eigen::Quaterniond Q_bfp;
    vins_tf::composeBaseFootprint(P_body, Q_body, RIO, TIO,
                                  vins_tf::kBaseZWheelRadius, P_bfp, Q_bfp);
    geometry_msgs::msg::TransformStamped ts;
    ts.header.stamp    = stamp;
    ts.header.frame_id = "odom";       // 도킹 앵커와 같은 트리에서 소비
    ts.child_frame_id  = "base_vins";  // ⚠️ body 금지 — map→body와 이중부모 플리핑
    ts.transform.translation.x = P_bfp.x();
    ts.transform.translation.y = P_bfp.y();
    ts.transform.translation.z = P_bfp.z();
    ts.transform.rotation.x    = Q_bfp.x();
    ts.transform.rotation.y    = Q_bfp.y();
    ts.transform.rotation.z    = Q_bfp.z();
    ts.transform.rotation.w    = Q_bfp.w();
    return ts;
}

void pubLatestOdometry(const Eigen::Vector3d &P, const Eigen::Quaterniond &Q,
                       const Eigen::Vector3d &V, const double &t)
{
    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp            = rclcpp::Time(static_cast<int64_t>(t * 1e9));
    odometry.header.frame_id         = "map";
    odometry.pose.pose.position.x    = P.x();
    odometry.pose.pose.position.y    = P.y();
    odometry.pose.pose.position.z    = P.z();
    odometry.pose.pose.orientation.x = Q.x();
    odometry.pose.pose.orientation.y = Q.y();
    odometry.pose.pose.orientation.z = Q.z();
    odometry.pose.pose.orientation.w = Q.w();
    odometry.twist.twist.linear.x    = V.x();
    odometry.twist.twist.linear.y    = V.y();
    odometry.twist.twist.linear.z    = V.z();
    pub_latest_odometry->publish(odometry);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = odometry.header;
    pose.pose   = odometry.pose.pose;
    pub_imu_pose->publish(pose);

    // [SW1-1837] 고주기 body TF — 최적화 후 발행(저주기, 100~500ms 지연)만으로는
    //   실시간 소비(rviz TF 비교·nav/도킹)에 부적합해서, IMU 전파 자세를 TF로도 송출.
    //   ON 시 pubTF의 저주기 map→body는 중단(같은 프레임 이중 송출 = 널뛰기 방지).
    //   382Hz는 과잉이라 100Hz로 스로틀. 매 최적화 완료 시 예측이 보정값으로
    //   재기저되며 mm·0.0x° 미세 점프가 있는 것은 정상(속도는 TF 미분 말고
    //   imu_propagate twist 사용 권장).
    if (PUB_HF_BODY_TF && g_br)
    {
        static double last_tf_t = -1.0;
        // 스로틀 주기 = 1/HF_BODY_TF_RATE_HZ (기본 100Hz = 종전 하드코딩). 무선 원격
        //   구독 시 이 발행률이 pps를 지배 — 08-05 실측: 100Hz가 RELIABLE 재전송
        //   증폭으로 496pkt/s가 되어 ESP32 링크 붕괴(ping 100% 손실), 20Hz면 생존.
        const double hf_period = 1.0 / HF_BODY_TF_RATE_HZ;
        if (t - last_tf_t >= hf_period || t < last_tf_t)  // 스로틀 (역행 시 리셋)
        {
            // 발행단 스무딩 — 예측(IMU 100Hz)이 매 최적화 완료(~10-15Hz)마다 보정값으로
            //   스냅하는 왕복이 실기에서 가시적 떨림으로 나타남(정지 시 = 최적화 지터,
            //   주행 시 증가 = 지연 창 300~500ms 동안의 데드레코닝 오차). 시정수 50ms
            //   저역 필터로 10~15Hz 스냅을 ~4~5배 감쇠, 추가 지연 ~50ms는 대체한
            //   저주기 지연(300~500ms) 대비 무시 가능. imu_propagate 토픽은 원본 유지.
            constexpr double kTeleportPosM   = 0.5;   // 재초기화·점프 감지 → 즉시 추종
            static bool               hf_init = false;
            static Eigen::Vector3d    hf_P;
            static Eigen::Quaterniond hf_Q;
            const double dt_tf = (last_tf_t < 0.0 || t < last_tf_t) ? hf_period : (t - last_tf_t);
            if (!hf_init || t < last_tf_t || HF_BODY_TF_TAU <= 0.0 ||
                (P - hf_P).norm() > kTeleportPosM)
            {
                hf_init = true;
                hf_P    = P;
                hf_Q    = Q;
            }
            else
            {
                const double alpha = 1.0 - std::exp(-dt_tf / HF_BODY_TF_TAU);
                hf_P += alpha * (P - hf_P);
                hf_Q = hf_Q.slerp(alpha, Q).normalized();
            }
            last_tf_t = t;
            geometry_msgs::msg::TransformStamped ts;
            ts.header                  = odometry.header;
            ts.child_frame_id          = "body";
            ts.transform.translation.x = hf_P.x();
            ts.transform.translation.y = hf_P.y();
            ts.transform.translation.z = hf_P.z();
            ts.transform.rotation.x    = hf_Q.x();
            ts.transform.rotation.y    = hf_Q.y();
            ts.transform.rotation.z    = hf_Q.z();
            ts.transform.rotation.w    = hf_Q.w();
            // [docking] odom→base_vins 는 map→body와 같은 TFMessage로 묶어 발행 —
            //   개별 발행 시 패킷이 2배가 되어 08-05 ESP32 무선 붕괴(496pkt/s) 재현 위험.
            //   스무딩(hf_P/hf_Q)을 거친 pose를 쓰므로 base_vins도 동일하게 부드럽다.
            if (PUB_ODOM_BASE_VINS_TF)
                g_br->sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{
                    ts, makeOdomBaseVinsTS(ts.header.stamp, hf_P, hf_Q)});
            else
                g_br->sendTransform(ts);
        }
    }
}

void printStatistics(const Estimator &estimator, double t)
{
    if (estimator.solver_flag != Estimator::SolverFlag::NON_LINEAR)
        return;
    // 위치를 터미널 한 줄 덮어쓰기(\r)로 찍는 출력 — 기본 끔, VINS_PRINT_POSITION 이 있을 때만.
    // 까닭: 서비스로 돌면 journald 가 \r 줄을 글자 아닌 덩어리([N blob data])로 쌓아 읽을 수 없고
    //   양만 많다(edieOS .125 12-17: 186분 5,935줄 = journal 의 11 %). 진단 로그 관례(estimator.cpp VINS_*_LOG)와 같은 모양.
    static const bool print_position = (std::getenv("VINS_PRINT_POSITION") != nullptr);
    if (print_position)
        printf("position: %f, %f, %f\r", estimator.Ps[WINDOW_SIZE].x(), estimator.Ps[WINDOW_SIZE].y(),
               estimator.Ps[WINDOW_SIZE].z());

    if (SHOW_TRACK && g_node)
    {
        auto logger = g_node->get_logger();
        RCLCPP_DEBUG_STREAM(logger, "extirnsic tic: " << estimator.tic[0].transpose());
        RCLCPP_DEBUG_STREAM(logger, "extrinsic ric: " << Utility::R2ypr(estimator.ric[0]).transpose());
        // [SW1-1959] 경로가 비면(기록 꺼짐) 건너뛰고, 쓰더라도 10 s 에 한 번만(값은 천천히 변함 — eMMC 마모 줄이기)
        static vins_output_dir::WriteThrottle ex_throttle(vins_output_dir::kExtrinsicWritePeriodS);
        const double now_s = std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        if (ESTIMATE_EXTRINSIC && !EX_CALIB_RESULT_PATH.empty() && ex_throttle.Due(now_s))
        {
            cv::FileStorage fs(EX_CALIB_RESULT_PATH, cv::FileStorage::WRITE);
            Eigen::Matrix3d eigen_R = estimator.ric[0];
            Eigen::Vector3d eigen_T = estimator.tic[0];
            cv::Mat cv_R, cv_T;
            cv::eigen2cv(eigen_R, cv_R);
            cv::eigen2cv(eigen_T, cv_T);
            fs << "extrinsicRotation" << cv_R << "extrinsicTranslation" << cv_T;
            fs.release();
        }
        RCLCPP_DEBUG(logger, "vo solver costs: %f ms", t);
    }

    sum_of_path += (estimator.Ps[WINDOW_SIZE] - last_path).norm();
    last_path = estimator.Ps[WINDOW_SIZE];
    if (ESTIMATE_TD && g_node)
        RCLCPP_DEBUG(g_node->get_logger(), "td %f", estimator.td);
}

void pubOdometry(const Estimator &estimator, const std_msgs::msg::Header &header)
{
    double stamp = rclcpp::Time(header.stamp).seconds();
    if (pubOdometry_current_time < 0)
        pubOdometry_current_time = stamp;
    double dt                = stamp - pubOdometry_current_time;
    pubOdometry_current_time = stamp;

    if (estimator.solver_flag == Estimator::SolverFlag::NON_LINEAR)
    {
        nav_msgs::msg::Odometry odometry;
        odometry.header          = header;
        odometry.header.frame_id = "map";
        odometry.child_frame_id  = "map";
        // [reboot-pose-seed] 재초기화 시드 합성: published = T_seed ∘ session.
        //   시드 미사용/미발동이면 무변경(seedTransform은 no-op).
        Vector3d seed_P = estimator.Ps[WINDOW_SIZE];
        Matrix3d seed_R = estimator.Rs[WINDOW_SIZE];
        estimator.displayTransform(seed_P, seed_R);
        // 속도 방향도 동일 사슬 회전(net 회전 = displayTransform의 R 사슬)
        Vector3d net_p = Vector3d::Zero();
        Matrix3d net_R = Matrix3d::Identity();
        estimator.displayTransform(net_p, net_R);
        Vector3d seed_V = net_R * estimator.Vs[WINDOW_SIZE];
        Quaterniond tmp_Q        = Quaterniond(seed_R);
        odometry.pose.pose.position.x    = seed_P.x();
        odometry.pose.pose.position.y    = seed_P.y();
        odometry.pose.pose.position.z    = seed_P.z();
        odometry.pose.pose.orientation.x = tmp_Q.x();
        odometry.pose.pose.orientation.y = tmp_Q.y();
        odometry.pose.pose.orientation.z = tmp_Q.z();
        odometry.pose.pose.orientation.w = tmp_Q.w();
        odometry.twist.twist.linear.x    = seed_V.x();
        odometry.twist.twist.linear.y    = seed_V.y();
        odometry.twist.twist.linear.z    = seed_V.z();
        pub_odometry->publish(odometry);

        Vector3d delta_p = estimator.Ps[WINDOW_SIZE] - estimator.Ps[WINDOW_SIZE - 2];
        Vector3d delta_v = estimator.Vs[WINDOW_SIZE] - estimator.Vs[WINDOW_SIZE - 2];
        std_msgs::msg::Float64 rosp, rosv, rost;
        rosp.data = delta_p.norm();
        rosv.data = delta_v.norm();
        rost.data = dt;
        pub_delta_p->publish(rosp);
        pub_delta_v->publish(rosv);
        pub_delta_t->publish(rost);

        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header          = header;
        pose_stamped.header.frame_id = "map";
        pose_stamped.pose            = odometry.pose.pose;
        path.header                  = header;
        path.header.frame_id         = "map";
        path.poses.push_back(pose_stamped);
        pub_path->publish(path);

        Vector3d    correct_t;
        Quaterniond correct_q;
        correct_t = estimator.drift_correct_r * estimator.Ps[WINDOW_SIZE] + estimator.drift_correct_t;
        correct_q = estimator.drift_correct_r * estimator.Rs[WINDOW_SIZE];
        odometry.pose.pose.position.x    = correct_t.x();
        odometry.pose.pose.position.y    = correct_t.y();
        odometry.pose.pose.position.z    = correct_t.z();
        odometry.pose.pose.orientation.x = correct_q.x();
        odometry.pose.pose.orientation.y = correct_q.y();
        odometry.pose.pose.orientation.z = correct_q.z();
        odometry.pose.pose.orientation.w = correct_q.w();

        pose_stamped.pose         = odometry.pose.pose;
        relo_path.header          = header;
        relo_path.header.frame_id = "map";
        relo_path.poses.push_back(pose_stamped);
        pub_relo_path->publish(relo_path);

        if (!VINS_RESULT_PATH.empty())   // [SW1-1959] 폴더를 명시했을 때만 궤적 CSV(parameters.cpp 설명)
        {
        ofstream foutC(VINS_RESULT_PATH, ios::app);
        foutC.setf(ios::fixed, ios::floatfield);
        foutC.precision(0);
        foutC << stamp * 1e9 << ",";
        foutC.precision(5);
        foutC << estimator.Ps[WINDOW_SIZE].x() << "," << estimator.Ps[WINDOW_SIZE].y() << ","
              << estimator.Ps[WINDOW_SIZE].z() << "," << tmp_Q.w() << "," << tmp_Q.x() << ","
              << tmp_Q.y() << "," << tmp_Q.z() << "," << estimator.Vs[WINDOW_SIZE].x() << ","
              << estimator.Vs[WINDOW_SIZE].y() << "," << estimator.Vs[WINDOW_SIZE].z() << ","
              << endl;
        foutC.close();
        }
    }
}

void pubKeyPoses(const Estimator &estimator, const std_msgs::msg::Header &header)
{
    if (estimator.key_poses.empty())
        return;
    visualization_msgs::msg::Marker key_poses;
    key_poses.header             = header;
    key_poses.header.frame_id    = "map";
    key_poses.ns                 = "key_poses";
    key_poses.type               = visualization_msgs::msg::Marker::SPHERE_LIST;
    key_poses.action             = visualization_msgs::msg::Marker::ADD;
    key_poses.pose.orientation.w = 1.0;
    key_poses.lifetime           = rclcpp::Duration(0, 0);
    key_poses.id      = 0;
    key_poses.scale.x = 0.05;
    key_poses.scale.y = 0.05;
    key_poses.scale.z = 0.05;
    key_poses.color.r = 1.0;
    key_poses.color.a = 1.0;

    for (int i = 0; i <= WINDOW_SIZE; i++)
    {
        geometry_msgs::msg::Point pose_marker;
        Vector3d correct_pose = estimator.key_poses[i];
        pose_marker.x = correct_pose.x();
        pose_marker.y = correct_pose.y();
        pose_marker.z = correct_pose.z();
        key_poses.points.push_back(pose_marker);
    }
    pub_key_poses->publish(key_poses);
}

void pubCameraPose(const Estimator &estimator, const std_msgs::msg::Header &header)
{
    int idx2 = WINDOW_SIZE - 1;
    if (estimator.solver_flag == Estimator::SolverFlag::NON_LINEAR)
    {
        int         i = idx2;
        Vector3d    P = estimator.Ps[i] + estimator.Rs[i] * estimator.tic[0];
        Quaterniond R = Quaterniond(estimator.Rs[i] * estimator.ric[0]);

        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header          = header;
        pose_stamped.header.frame_id = "map";
        pose_stamped.pose.position.x = P.x();
        pose_stamped.pose.position.y = P.y();
        pose_stamped.pose.position.z = P.z();
        pose_stamped.pose.orientation.x = R.x();
        pose_stamped.pose.orientation.y = R.y();
        pose_stamped.pose.orientation.z = R.z();
        pose_stamped.pose.orientation.w = R.w();
        pub_camera_pose->publish(pose_stamped);

        cameraposevisual.reset();
        cameraposevisual.add_pose(P, R);
        cameraposevisual.publish_by(pub_camera_pose_visual, pose_stamped.header);
    }
}

void pubIMUPose(const Estimator &estimator, const std_msgs::msg::Header &header)
{
    if (estimator.solver_flag == Estimator::SolverFlag::NON_LINEAR)
    {
        Vector3d    P = estimator.Ps[WINDOW_SIZE];
        Quaterniond R = Quaterniond(estimator.Rs[WINDOW_SIZE]);

        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header             = header;
        pose_stamped.header.frame_id    = "map";
        pose_stamped.pose.position.x    = P.x();
        pose_stamped.pose.position.y    = P.y();
        pose_stamped.pose.position.z    = P.z();
        pose_stamped.pose.orientation.x = R.x();
        pose_stamped.pose.orientation.y = R.y();
        pose_stamped.pose.orientation.z = R.z();
        pose_stamped.pose.orientation.w = R.w();
        pub_imu_pose->publish(pose_stamped);
    }
}

void pubPointCloud(const Estimator &estimator, const std_msgs::msg::Header &header)
{
    sensor_msgs::msg::PointCloud point_cloud;
    point_cloud.header = header;

    for (auto &it_per_id : estimator.f_manager.feature)
    {
        if (it_per_id.is_dynamic)
            continue;
        int used_num = it_per_id.feature_per_frame.size();
        if (!(used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))
            continue;
        if (it_per_id.start_frame > WINDOW_SIZE * 3.0 / 4.0 || it_per_id.solve_flag != 1)
            continue;

        int      imu_i = it_per_id.start_frame;
        double   depth = it_per_id.feature_per_frame[0].depth;
        Vector3d pts_i = depth == 0 ?
                             it_per_id.feature_per_frame[0].point * it_per_id.estimated_depth :
                             it_per_id.feature_per_frame[0].point * depth;
        Vector3d w_pts_i = estimator.Rs[imu_i] * (estimator.ric[0] * pts_i + estimator.tic[0]) +
                           estimator.Ps[imu_i];
        geometry_msgs::msg::Point32 p;
        p.x = w_pts_i(0); p.y = w_pts_i(1); p.z = w_pts_i(2);
        point_cloud.points.push_back(p);
    }
    pub_point_cloud->publish(point_cloud);

    sensor_msgs::msg::PointCloud margin_cloud;
    margin_cloud.header = header;
    for (auto &it_per_id : estimator.f_manager.feature)
    {
        if (it_per_id.is_dynamic)
            continue;
        int used_num = it_per_id.feature_per_frame.size();
        if (!(used_num >= 2 && it_per_id.start_frame < WINDOW_SIZE - 2))
            continue;
        if (it_per_id.start_frame == 0 && it_per_id.feature_per_frame.size() <= 2 &&
            it_per_id.solve_flag == 1)
        {
            int      imu_i = it_per_id.start_frame;
            double   depth = it_per_id.feature_per_frame[0].depth;
            Vector3d pts_i = depth == 0 ?
                                 it_per_id.feature_per_frame[0].point * it_per_id.estimated_depth :
                                 it_per_id.feature_per_frame[0].point * depth;
            Vector3d w_pts_i = estimator.Rs[imu_i] * (estimator.ric[0] * pts_i + estimator.tic[0]) +
                               estimator.Ps[imu_i];
            geometry_msgs::msg::Point32 p;
            p.x = w_pts_i(0); p.y = w_pts_i(1); p.z = w_pts_i(2);
            margin_cloud.points.push_back(p);
        }
    }
    pub_margin_cloud->publish(margin_cloud);
}

void pubTF(const Estimator &estimator, const std_msgs::msg::Header &header)
{
    if (estimator.solver_flag != Estimator::SolverFlag::NON_LINEAR || !g_br)
        return;

    // [reboot-pose-seed] map→body TF에도 시드 합성(odometry와 동일 프레임 유지)
    Vector3d correct_t = estimator.Ps[WINDOW_SIZE];
    Matrix3d correct_R = estimator.Rs[WINDOW_SIZE];
    estimator.displayTransform(correct_t, correct_R);
    Quaterniond correct_q(correct_R);

    geometry_msgs::msg::TransformStamped ts;
    ts.header         = header;
    ts.header.frame_id= "map";
    ts.child_frame_id = "body";
    ts.transform.translation.x = correct_t(0);
    ts.transform.translation.y = correct_t(1);
    ts.transform.translation.z = correct_t(2);
    ts.transform.rotation.x = correct_q.x();
    ts.transform.rotation.y = correct_q.y();
    ts.transform.rotation.z = correct_q.z();
    ts.transform.rotation.w = correct_q.w();
    // [SW1-1837] 고주기 body TF 사용 시 저주기 송출 중단 — 같은 프레임을 두 소스가
    //   쏘면 rviz/소비자에서 최적화값(과거)과 예측값(현재) 사이를 널뛰기함.
    //   body→camera(아래)는 extrinsic이라 저주기로 충분, 그대로 유지.
    // [docking] odom→base_vins 도 map→body와 같은 가드 아래에서만 발행 —
    //   HF 켜짐이면 HF 블록이 이 간선을 소유한다(단일 소스 보장). 묶음 발행은 패킷 수 유지.
    if (!PUB_HF_BODY_TF)
    {
        if (PUB_ODOM_BASE_VINS_TF)
            g_br->sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{
                ts, makeOdomBaseVinsTS(ts.header.stamp, correct_t, correct_q)});
        else
            g_br->sendTransform(ts);
    }

    Quaterniond ric_q(estimator.ric[0]);
    ts.header.frame_id = "body";
    ts.child_frame_id  = "camera";
    ts.transform.translation.x = estimator.tic[0].x();
    ts.transform.translation.y = estimator.tic[0].y();
    ts.transform.translation.z = estimator.tic[0].z();
    ts.transform.rotation.x = ric_q.x();
    ts.transform.rotation.y = ric_q.y();
    ts.transform.rotation.z = ric_q.z();
    ts.transform.rotation.w = ric_q.w();
    g_br->sendTransform(ts);

    nav_msgs::msg::Odometry odometry;
    odometry.header               = header;
    odometry.header.frame_id      = "map";
    odometry.pose.pose.position.x = estimator.tic[0].x();
    odometry.pose.pose.position.y = estimator.tic[0].y();
    odometry.pose.pose.position.z = estimator.tic[0].z();
    Quaterniond tmp_q{estimator.ric[0]};
    odometry.pose.pose.orientation.x = tmp_q.x();
    odometry.pose.pose.orientation.y = tmp_q.y();
    odometry.pose.pose.orientation.z = tmp_q.z();
    odometry.pose.pose.orientation.w = tmp_q.w();
    pub_extrinsic->publish(odometry);
}

void pubKeyframe(const Estimator &estimator)
{
    if (estimator.solver_flag == Estimator::SolverFlag::NON_LINEAR &&
        estimator.marginalization_flag == 0)
    {
        int         i = WINDOW_SIZE - 2;
        Vector3d    P = estimator.Ps[i];
        Quaterniond R = Quaterniond(estimator.Rs[i]);

        nav_msgs::msg::Odometry odometry;
        odometry.header.stamp    = rclcpp::Time(static_cast<int64_t>(estimator.Headers[WINDOW_SIZE - 2] * 1e9));
        odometry.header.frame_id = "map";
        odometry.pose.pose.position.x    = P.x();
        odometry.pose.pose.position.y    = P.y();
        odometry.pose.pose.position.z    = P.z();
        odometry.pose.pose.orientation.x = R.x();
        odometry.pose.pose.orientation.y = R.y();
        odometry.pose.pose.orientation.z = R.z();
        odometry.pose.pose.orientation.w = R.w();
        pub_keyframe_pose->publish(odometry);

        sensor_msgs::msg::PointCloud point_cloud;
        point_cloud.header.stamp = rclcpp::Time(static_cast<int64_t>(estimator.Headers[WINDOW_SIZE - 2] * 1e9));
        for (auto &it_per_id : estimator.f_manager.feature)
        {
            int frame_size = it_per_id.feature_per_frame.size();
            if (it_per_id.start_frame < WINDOW_SIZE - 2 &&
                it_per_id.start_frame + frame_size - 1 >= WINDOW_SIZE - 2 &&
                it_per_id.solve_flag == 1)
            {
                int      imu_i = it_per_id.start_frame;
                double   depth = it_per_id.feature_per_frame[0].depth;
                depth = depth == 0 ? it_per_id.estimated_depth : depth;
                Vector3d pts_i   = it_per_id.feature_per_frame[0].point * depth;
                Vector3d w_pts_i = estimator.Rs[imu_i] * (estimator.ric[0] * pts_i + estimator.tic[0]) +
                                   estimator.Ps[imu_i];
                geometry_msgs::msg::Point32 p;
                p.x = w_pts_i(0); p.y = w_pts_i(1); p.z = w_pts_i(2);
                point_cloud.points.push_back(p);

                int imu_j = WINDOW_SIZE - 2 - it_per_id.start_frame;
                sensor_msgs::msg::ChannelFloat32 p_2d;
                p_2d.values.push_back(it_per_id.feature_per_frame[imu_j].point.x());
                p_2d.values.push_back(it_per_id.feature_per_frame[imu_j].point.y());
                p_2d.values.push_back(it_per_id.feature_per_frame[imu_j].uv.x());
                p_2d.values.push_back(it_per_id.feature_per_frame[imu_j].uv.y());
                p_2d.values.push_back(it_per_id.feature_id);
                point_cloud.channels.push_back(p_2d);
            }
        }
        pub_keyframe_point->publish(point_cloud);
    }
}

void pubRelocalization(const Estimator &estimator)
{
    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp            = rclcpp::Time(static_cast<int64_t>(estimator.relo_frame_stamp * 1e9));
    odometry.header.frame_id         = "map";
    odometry.pose.pose.position.x    = estimator.relo_relative_t.x();
    odometry.pose.pose.position.y    = estimator.relo_relative_t.y();
    odometry.pose.pose.position.z    = estimator.relo_relative_t.z();
    odometry.pose.pose.orientation.x = estimator.relo_relative_q.x();
    odometry.pose.pose.orientation.y = estimator.relo_relative_q.y();
    odometry.pose.pose.orientation.z = estimator.relo_relative_q.z();
    odometry.pose.pose.orientation.w = estimator.relo_relative_q.w();
    odometry.twist.twist.linear.x    = estimator.relo_relative_yaw;
    odometry.twist.twist.linear.y    = estimator.relo_frame_index;
    pub_relo_relative_pose->publish(odometry);
}

void pubTrackImg(const cv_bridge::CvImageConstPtr &img_ptr)
{
    sensor_msgs::msg::CompressedImage image_up;
    image_up.format = "jpeg";
    std::vector<uchar> encodeing;
    cv::imencode(".jpg", img_ptr->image, encodeing);
    image_up.data.assign(encodeing.begin(), encodeing.end());
    // pub_match publishes Image, not CompressedImage — publish raw instead
    pub_match->publish(*img_ptr->toImageMsg());
}

void pubTrackImg(const sensor_msgs::msg::Image::SharedPtr &img_msg)
{
    pub_match->publish(*img_msg);
}

void pubTrackImg(const cv::Mat &img)
{
    if (!img.empty())
        pub_match->publish(*cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", img).toImageMsg());
}
