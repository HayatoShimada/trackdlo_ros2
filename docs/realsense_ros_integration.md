# realsense-ros 統合設計書

## 1. 背景・目的

### 現状の問題

`trackdlo_node`（C++）は librealsense2 SDK を**ノード内部で直接呼び出してカメラを占有**している。
これにより以下の問題が生じている：

- `realsense2_camera`（realsense-ros）と同時起動できない（デバイスを二重取得しようとするとクラッシュ）
- カメラ設定がコード/パラメータに埋め込まれており、realsense-ros が持つ豊富なフィルタ・設定が使えない
- ROS2 のエコシステム（rosbag 再生、他ノードとのデータ共有、フィルタノード挟み込み）が機能しない

### 目標

| 現状 | 目標 |
|------|------|
| trackdlo_node が SDK でカメラを直接叩く | realsense2_camera ノードがトピック配信し、trackdlo_node はそれを購読 |
| カメラ占有のためデータ共有不可 | 点群・RGB・深度を任意のノードが購読可能 |
| realsense-ros と共存不可 | realsense-ros を正式カメラドライバとして使用 |

---

## 2. 現状アーキテクチャ

```
trackdlo_node (C++)
├── [内部] librealsense2 SDK
│     rs2::pipeline → rs2::frameset → color_frame + depth_frame
│     rs2::align でdepthをcolorに位置合わせ
│     get_intrinsics() でfx/fy/cx/cy取得
│
└── [内部] camera_loop() スレッド ─── 常時ループ
          ↓
      cv::Mat BGR + cv::Mat Z16 → process_frame()
```

### SDK 使用箇所（trackdlo_node.cpp）

| 行 | 用途 |
|----|------|
| L11 | `#include <librealsense2/rs.hpp>` |
| L293 | `rs2::pipeline rs_pipe_` メンバ変数 |
| L294 | `rs2::align rs_align_{RS2_STREAM_COLOR}` メンバ変数 |
| L295 | `std::thread camera_thread_` |
| L296 | `std::atomic<bool> running_` |
| L456–530 | `init_camera()`: デバイス設定・パイプライン起動・`get_intrinsics()` |
| L533–633 | `camera_loop()`: `wait_for_frames()` ループ・BGR/Z16 変換・HSV 処理 |

### `process_frame()` の現シグネチャ（変更なし）

```cpp
void process_frame(
    const Mat & cur_image_orig,   // CV_8UC3 BGR
    const Mat & cur_depth,        // CV_16UC1 Z16 (mm)
    const rclcpp::Time & stamp);
```

`PipelineManager::process()` もシグネチャは変えない。

---

## 3. 目標アーキテクチャ

```
realsense2_camera ノード（realsense-ros）
    │  /camera/color/image_raw           (Image, rgb8)
    │  /camera/aligned_depth_to_color/image_raw  (Image, 16UC1)
    │  /camera/aligned_depth_to_color/camera_info (CameraInfo)
    │  /camera/depth/color/points        (PointCloud2) ← フィルタ処理に使用可能
    ↓
  message_filters::ApproximateTimeSynchronizer
    │ (RGB + depth を同期)
    ↓
trackdlo_node::on_sync_frames(rgb_msg, depth_msg)
    │  cv_bridge で cv::Mat に変換
    ↓
process_frame(color, depth, stamp)  ← シグネチャ変更なし
    ↓
PipelineManager::process(...)       ← シグネチャ変更なし
```

> **ポイント**: `process_frame()` と `PipelineManager` は変更しない。
> 変更は trackdlo_node の「入口」（SDK → ROS2 subscriber）のみ。

---

## 4. trackdlo_node.cpp の変更設計

### 4-1. 削除するもの

| 対象 | 理由 |
|------|------|
| `#include <librealsense2/rs.hpp>` | SDK 依存除去 |
| `rs2::pipeline rs_pipe_` | 不要 |
| `rs2::align rs_align_` | 不要 |
| `std::thread camera_thread_` | camera_loop は callback に置き換え |
| `std::atomic<bool> running_` | スレッド管理不要 |
| `void init_camera()` | SDK 初期化ロジック全体 |
| `void camera_loop()` | SDK フレームループ全体 |
| `camera_width`, `camera_height`, `camera_fps`, `camera_serial_no` パラメータ | realsense-ros 側で管理 |
| `rgb_pub_`, `depth_pub_` の再配信 | realsense-ros が直接配信するため不要 |

### 4-2. 追加するもの

#### (a) カメラ情報購読（1回限り）

```cpp
// コンストラクタ内
camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
    camera_info_topic_,
    rclcpp::QoS(1).transient_local(),  // 最初の1メッセージを受け取れるようにTRANSIENT_LOCAL
    std::bind(&TrackDLONode::on_camera_info, this, std::placeholders::_1));
```

```cpp
void on_camera_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg)
{
    // K行列からprojection_matrix_を構成
    // msg.k = [fx, 0, cx, 0, fy, cy, 0, 0, 1] (行優先、3×3)
    proj_matrix_.setZero();
    proj_matrix_(0, 0) = msg.k[0];  // fx
    proj_matrix_(0, 2) = msg.k[2];  // cx
    proj_matrix_(1, 1) = msg.k[4];  // fy
    proj_matrix_(1, 2) = msg.k[5];  // cy
    proj_matrix_(2, 2) = 1.0;
    received_proj_matrix_ = true;
    // 購読は1回で十分なので解除する
    camera_info_sub_.reset();
}
```

> **注意**: 現在 `init_camera()` では `get_intrinsics()` から同じ4値を取得して
> 同じ行列を組み立てている（L472–477）。ロジックは同一。

#### (b) RGB + Depth 同期購読

```cpp
// コンストラクタ内（image_transport ではなく message_filters を使う）
rgb_sub_.subscribe(this, rgb_topic_);
depth_sub_.subscribe(this, depth_topic_);

// 同期ポリシー: 最大キュー10、時刻ズレ許容0.05秒
sync_ = std::make_shared<
    message_filters::ApproximateTimeSynchronizer<
        sensor_msgs::msg::Image,
        sensor_msgs::msg::Image>>(
    rgb_sub_, depth_sub_, 10,
    rclcpp::Duration::from_seconds(0.05));

sync_->registerCallback(
    std::bind(&TrackDLONode::on_sync_frames, this,
              std::placeholders::_1, std::placeholders::_2));
```

#### (c) 同期コールバック

```cpp
void on_sync_frames(
    const sensor_msgs::msg::Image::ConstSharedPtr & rgb_msg,
    const sensor_msgs::msg::Image::ConstSharedPtr & depth_msg)
{
    // proj_matrix が未取得なら処理しない
    if (!received_proj_matrix_) {
        return;
    }

    // ① ROS2 Image → cv::Mat
    //    realsense-ros は RGB8 で配信するため bgr8 変換を指定
    cv::Mat color = cv_bridge::toCvShare(rgb_msg, "bgr8")->image;
    cv::Mat depth = cv_bridge::toCvShare(depth_msg)->image;
    //    depth は 16UC1 (mm単位) のまま渡す。PipelineManager内で /1000.0 して m変換済み。

    // ② HSV セグメンテーション（segmentation_mode_ == "internal" の場合）
    //    ※現 camera_loop() の L575–607 相当をここに移植
    if (segmentation_mode_ == "internal") {
        cv::Mat hsv, mask;
        cv::cvtColor(color, hsv, cv::COLOR_BGR2HSV);
        cv::inRange(hsv, hsv_lower_, hsv_upper_, mask);
        // モルフォロジー処理
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
        cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
        pipeline_manager_->set_external_mask(mask);
        // マスク・オーバーレイを配信
        // （既存の publish ロジックをそのまま移植）
    }

    // ③ process_frame() 呼び出し（シグネチャ変更なし）
    rclcpp::Time stamp = rgb_msg->header.stamp;
    process_frame(color, depth, stamp);
}
```

#### (d) 新規メンバ変数

```cpp
// message_filters 購読者（image_transport::Subscriber ではなく message_filters を使う）
message_filters::Subscriber<sensor_msgs::msg::Image> rgb_sub_;
message_filters::Subscriber<sensor_msgs::msg::Image> depth_sub_;

std::shared_ptr<
    message_filters::ApproximateTimeSynchronizer<
        sensor_msgs::msg::Image,
        sensor_msgs::msg::Image>> sync_;

rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
```

### 4-3. 変更しないもの

- `process_frame(const Mat &, const Mat &, const rclcpp::Time &)` — シグネチャ・実装ともに変更なし
- `PipelineManager::process(...)` — 変更なし
- CPD-LLE アルゴリズム全体 — 変更なし
- セグメンテーション購読 (`/trackdlo/segmentation_mask`) — 変更なし
- Start/Stop/Reset サービス — 変更なし
- 状態機械 (`State`) — 変更なし

---

## 5. CMakeLists.txt の変更設計（trackdlo_core）

```cmake
# 削除
find_package(realsense2 REQUIRED)

# trackdlo 実行ファイルのリンク: ${realsense2_LIBRARY} を削除
target_link_libraries(trackdlo
    trackdlo_core
    # ${realsense2_LIBRARY}  ← 削除
)

# ament_target_dependencies に realsense2 は不要
# message_filters は既に追加済みなので変更不要
```

---

## 6. 新 launch ファイル設計

### ファイル名: `trackdlo_realsense.launch.py`

カメラドライバとトラッキングを**1ファイルで起動**する統合 launch。

```
trackdlo_realsense.launch.py
│
├── [IncludeLaunchDescription] realsense2_camera/rs_launch.py
│     ├── rgb_camera.color_profile:   '424x240x30'  (または高解像度 '1280x720x15')
│     ├── depth_module.depth_profile: '424x240x30'
│     ├── align_depth.enable:         true   ← trackdlo が aligned depth を要求
│     ├── pointcloud.enable:          true   ← 点群配信（フィルタノード向け）
│     ├── pointcloud.ordered_pc:      true
│     ├── temporal_filter.enable:     true   ← 深度の時間方向ノイズ除去
│     ├── decimation_filter.enable:   false  ← 解像度変更はしない（要検討）
│     └── serial_no:                  ''     ← 複数台の場合はここで指定
│
├── [Node] trackdlo_core/trackdlo
│     └── parameters: realsense_params.yaml
│
├── [Node] trackdlo_core/init_tracker
│     └── parameters: realsense_params.yaml
│
├── [Node] trackdlo_utils/composite_view
│     └── parameters: realsense_params.yaml
│
├── [Node] trackdlo_utils/param_tuner
│
├── [Condition: segmentation_mode==sam2]
│    [Node] trackdlo_segmentation/sam2_segmentation
│
└── [Condition: rviz==true]
     [Node] rviz2
```

### 起動引数

| 引数 | デフォルト | 説明 |
|------|-----------|------|
| `segmentation_mode` | `internal` | `internal` / `external` / `sam2` |
| `rviz` | `true` | RViz2 の起動有無 |
| `color_profile` | `424x240x30` | カメラ解像度・FPS |
| `depth_profile` | `424x240x30` | 深度解像度・FPS |

### 既存 launch との関係

| ファイル | 役割 | 状態 |
|----------|------|------|
| `camera.launch.py` | カメラのみ起動（デバッグ・単体確認用） | **存続** |
| `trackdlo.launch.py` | trackdlo のみ起動（`camera.launch.py` と併用） | **存続** |
| `trackdlo_realsense.launch.py` | カメラ＋trackdlo を一括起動（通常運用） | **新規追加** |

---

## 7. データフロー（変更後）

```
[RealSense カメラ]
    |
[realsense2_camera ノード]
    |
    +──────────────────────────────────────────────────────────────+
    | /camera/color/image_raw          (Image, rgb8)               |
    | /camera/aligned_depth_to_color/  (Image, 16UC1)              |
    |   image_raw                                                   |
    | /camera/aligned_depth_to_color/  (CameraInfo) ─→ proj_matrix_|
    |   camera_info                                                 |
    | /camera/depth/color/points       (PointCloud2) ─→ 将来のフィルタ処理用|
    +──────────────────────────────────────────────────────────────+
    |                           ↓ ApproximateTimeSynchronizer
    |                    [trackdlo_node]
    |                    on_sync_frames()
    |                           ↓
    |                    process_frame()
    |                           ↓
    |                    PipelineManager::process()
    |                    (点群生成 → CPD-LLE)
    |
    +──→ [init_tracker]     ← /camera/color/image_raw + depth + camera_info
    +──→ [segmentation]     ← /camera/color/image_raw
    +──→ [composite_view]   ← /trackdlo/results_img 等
```

---

## 8. 懸念点・要検討事項

### (1) realsense-ros のデフォルト画像エンコーディング

realsense-ros は RGB 画像を **`rgb8`** で配信する（librealsense2 の BGR8 とは逆）。
`cv_bridge::toCvShare(rgb_msg, "bgr8")` を使えば自動変換されるが、変換コスト（memcpy）が発生する。
→ `"rgb8"` のまま受け取って OpenCV 内で `cv::cvtColor(…, COLOR_RGB2BGR)` する方が明示的かもしれない。

### (2) ApproximateTimeSynchronizer の許容時刻誤差

- 現状の SDK 使用では `rs2::align` でフレームを完全同期している
- realsense-ros 経由では publish タイミングの揺れがあるため、許容値（`slop`）の調整が必要
- まず `0.05` 秒で試し、ドロップが多い場合は `0.1` まで広げる

### (3) カメラ intrinsics の取得タイミング

- `camera_info` は TRANSIENT_LOCAL QoS で配信されるため、trackdlo_node 起動後でも受け取れる
- ただし realsense2_camera が起動していない場合は永遠に受け取れない
- タイムアウト処理や警告ログの追加を検討

### (4) initialize.py の対応

- `initialize.py` は既に `/camera/color/image_raw` と `/camera/aligned_depth_to_color/image_raw` を購読している
- → **変更不要**

### (5) 既存の `rgb_pub_` / `depth_pub_` の扱い

- 現在 trackdlo_node が `/camera/color/image_raw` と `/camera/aligned_depth_to_color/image_raw` を**自前で配信**している
- realsense-ros に切り替えた後は realsense2_camera が配信するため、この再配信 publisher は削除可能
- composite_view や segmentation ノードはこのトピックを購読しているが、配信元が変わるだけなので問題なし

### (6) 将来の点群フィルタ活用

- realsense-ros が配信する `/camera/depth/color/points`（PointCloud2）は現状未使用
- 将来的には `PipelineManager` 内の点群生成ロジックを削除し、
  このトピックを受け取って mask でフィルタリングする構成に移行できる
- ただし今回の変更範囲には含めない

---

## 9. 実装順序（参考）

1. `trackdlo_core/CMakeLists.txt`: `realsense2` 依存を削除
2. `trackdlo_core/package.xml`: `realsense2` 依存を削除
3. `trackdlo_node.cpp`:
   a. `#include <librealsense2/rs.hpp>` を削除
   b. メンバ変数の置き換え（rs2 → message_filters）
   c. `init_camera()` を `on_camera_info()` に置き換え
   d. `camera_loop()` を `on_sync_frames()` に置き換え
   e. コンストラクタの subscriber 設定を更新
4. `trackdlo_bringup/launch/trackdlo_realsense.launch.py` を新規作成
5. ビルド確認: `colcon build --packages-select trackdlo_core`
6. 動作確認: 別端末で `camera.launch.py` を起動し、`trackdlo_realsense.launch.py` で全体起動
