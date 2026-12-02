# TriOrb-ROS2-Types v1.2.4 (2026-04-20)

# triorb_cv_interface 
## triorb_cv_interface/msg 
### triorb_cv_interface/msg/BoundingBox.msg
```bash
# ==バウンディングボックス座標==
float32[] xtl_ytl_xbr_ybr       # [Left-top-x, Left-top-y, Right-bottom-x, Right-bottom-y] [pix]
```

### triorb_cv_interface/msg/Detection.msg
```bash
# ==物体検出結果==
std_msgs/Header header      # Timestamp
uint32 det_num              # Number of detections
BoundingBox[] boxes         # BoundingBoxs
float64[] scores            # Detection scores
string[] labels             # Object types
```

## triorb_cv_interface/srv

### triorb_cv_interface/srv/GetImage.srv
```bash
# ==画像取得サービス==

string fname
---
sensor_msgs/Image image
```

# triorb_sensor_interface 
## triorb_sensor_interface/msg

### triorb_sensor_interface/msg/BatteryStatus.msg
```bash
std_msgs/Header header          # header.stamp: 計測/受信時刻
                                # header.frame_id: 任意（例 "battery"）

uint32 remaining_mah            # 現在の残量 [mAh]
float32 remaining_percent       # 残容量 [%] (0.0〜100.0)
float32 total_voltage_v         # バッテリー全体電圧 [V]
bool is_charging                # 充電Flag
string battery_type             # バッテリー種類
BatteryModuleStatus[] modules
```

### triorb_sensor_interface/msg/CameraDevice.msg
```bash
#==カメラデバイス==
std_msgs/Header header      # Timestamp
string device               # Path of camera device
string topic                # Topic name of camera image
string id                   # Frame ID of the camera image topic
string state                # Camera device status (sleep | wakeup | awake)
int16 rotation              # Rotation of the camera image
int16 exposure              # Camera Exposure
float32 gamma               # Gamma correction value
float32 timer               # Data collection cycle [s]
```

### triorb_sensor_interface/msg/ImuSensor.msg
```bash
#==IMUセンサ==
std_msgs/Header header # Timestamp
float32 yaw
float32 pitch
float32 roll
```

### triorb_sensor_interface/msg/BatteryCanFrame.msg
```bash
uint32 id
bool is_rtr
bool is_extended
bool is_error
uint8 dlc
uint8[8] data
```

### triorb_sensor_interface/msg/BatteryModuleStatus.msg
```bash
# モジュール単位のバッテリー状態

uint8 module_id                 # モジュールID（1,2,...）

float32 voltage_v               # モジュール電圧 [V]

# モジュール電流 [A]
# 符号ルール:
#   充電 = +（プラス）
#   放電 = -（マイナス）
float32 current_a
```

### triorb_sensor_interface/msg/Obstacles.msg
```bash
#==障害物==
std_msgs/Header header      # Timestamp
float32 forward      		# Distance to obstacle in forward [m]
float32 left      		    # Distance to obstacle in left [m]
float32 right      		    # Distance to obstacle in right [m]
float32 back      		    # Distance to obstacle in back [m]
```

### triorb_sensor_interface/msg/DistanceSensor.msg
```bash
#==距離センサ==
std_msgs/Header header      # Timestamp
float32 distance      		# Distance to obstacle [m]
uint8 confidence            # Signal reliability (0-100)
float32 hfov                # Horizontal detectable angle [deg]
float32 vfov                # Vertical detectable angle [deg]
float32 max_dist            # Maximum detectable distance [m]
float32 min_dist            # Minimum detectable distance [m]
float32[] mount_xyz         # Mounting location [m]
float32[] mount_ypr         # Mounting orientation [deg]
```

### triorb_sensor_interface/msg/PicoStatus.msg
```bash
#==制御ECUから取得できるステータス==
uint16 state
uint16 error
float32 voltage
uint8 lifter_state

# state フィールド（uint16 ビットフラグ）
# 0x8000 is_excite`（bool）：モータ励磁中
# 0x2000 is_moving`（bool）：移動中
# 0x0200 is_posdrv`（bool）：位置制御移動完了
# 0x0040 is_free`（bool）：電磁ブレーキ作動中（フリー）
# 0x0010 is_emergency`（bool）：非常停止中（2 連続確認で確定）
# 0x0001 is_success`（bool）：モータステータス取得成功
 
# error フィールド（uint16 ビットフラグ）
# 0x8000 motor_error`（bool）：モータ接続エラー（alarm=0x2D）
# 0x1000 voltage_error`（bool）：モータドライバが受け取っている電圧異常（alarm=0x25）
# 0x0001 pico_con_error`（bool）：Pico 接続エラー

# lifter_state フィールド ()
# 0x00: 位置不明(起動直後など)
# 0x01: 停止命令時
# 0x02: リフトアップ状態
# 0x03: リフトダウン状態
# 0x04: リフトアップ中
# 0x05: リフトダウン中
# 0x06: 中間点移動中
# 0x07: 中間点到達状態
# 0x08: STOP_ONWAY
# 0x09: リフトアップ状態、荷物偏り
# 0x0A: リフトアップ状態、空荷
# 0x0B: モータエラー（alarm）
# 0x0C: モータエラー（qstop）
# 0x0D: モータエラー（watchdog）
# 0x0E: IO接続異常
# 0x0F: 未定義
# 0xFE: リフト状態取得不可機体
# 0xFF: リフト機能無し
```


## triorb_sensor_interface/action 
### triorb_sensor_interface/action/CameraCalibrationInternal.action
```bash
# ==[Action] カメラ内部パラメーターキャリブレーションの実行==
# 参考：https://developer.mamezou-tech.com/robotics/vision/calibration-pattern/#asymmetry-circlegrid
# 参考：https://calib.io/pages/camera-calibration-pattern-generator
# > Width 280mm, Height 200mm, Rows 11, Cols 16, Spacing 20mm, Diameter 12mm

# --- Goal ---
uint16 rows                             # Calibration board definition: Rows
uint16 cols                             # Calibration board definition: Columns
float32 spacing                         # Calibration board definition: Circle Spacing [mm]
float32 diameter                        # Calibration board definition: Diameter [mm]
string src                              # Calibration target (Topic / device path / directory path / movie file path)
---
# --- Result ---
sensor_msgs/CompressedImage image       # Calibration result
float32 fx
float32 fy
float32 cx
float32 cy
float32 k1
float32 k2
float32 k3
float32 k4
---
# --- Feedback ---
string progress
sensor_msgs/CompressedImage image       # Image on the way
```

## triorb_sensor_interface/srv

### triorb_sensor_interface/srv/CameraCapture.srv
```bash
#==[Service] カメラキャプチャ指示==
CameraDevice[] request
---
string[] result
```

### triorb_sensor_interface/srv/GetDistanceSensor.srv
```bash
#==[Service] 距離センサ一覧の取得==
std_msgs/Empty request
---
string[] topic  # List of topic name
string[] state  # List of sensor state ( sleep | wakeup | awake )
```

### triorb_sensor_interface/srv/SetDistanceSensor.srv
```bash
#==[Service] 距離センサの設定指示==
string[] topic  # List of topic name
string[] state  # List of sensor state ( sleep | wakeup | awake )
---
string[] result
```

### triorb_sensor_interface/srv/CameraDevice.srv
```bash
#==[Service] カメラキャプチャ一覧の取得==
std_msgs/Empty request
---
CameraDevice[] result
```

### triorb_sensor_interface/srv/AutoGainTarget.srv
```bash
#==[Service] カメラの明るさ補正==
float32 target
---
bool success
string message
```

# triorb_slam_interface 
## triorb_slam_interface/msg

### triorb_slam_interface/msg/UInt32MultiArrayStamped.msg
```bash
#==uint32 array（Header付）==
std_msgs/Header header  # header
uint32[] data           # data array
```

### triorb_slam_interface/msg/XyArrayStamped.msg
```bash
#==（u16）X arrayと（u16）Y arrayの混合（Header付）==
std_msgs/Header header  # header
uint16[] x              # x array
uint16[] y              # y array
```

### triorb_slam_interface/msg/SlamStatus.msg
```bash
#==SLAMの実行状況==
string map_name  # map name
uint8 state      # mapping now, fix map... etc
uint8 error      # not working, map load failed... etc

#---slam operation status (bit flag)---
# 地図更新モード(0)ではなく固定地図モード(1)で動作している。
uint8 STATE_MAP_FIXED=1
# 自己位置推定が成立している。
uint8 STATE_LOCALIZED=2
# 地図保存処理中。
uint8 STATE_SAVING_MAP=4
# 地図読込処理中。
uint8 STATE_LOADING_MAP=8
# ユーザー操作などでSLAM本体を意図的に休止している。
uint8 STATE_PAUSED=16
# 地図ファイルの読込が完了しており、自己位置推定に使える地図名が確定している。
uint8 STATE_MAP_LOADED=32
# 地図読込完了後、自己位置推定が未成立または途切れている。
uint8 STATE_LOST=64

#---error state (bit flag)---
# SLAM本体が意図せず起動していない。
uint8 ERROR_NOT_WORKING=1
# 現在の起動または地図読込後に、まだ一度も自己位置推定が成立していない。
uint8 ERROR_NEVER_LOCALIZED=2
# 地図保存に失敗した。
uint8 ERROR_MAP_SAVE_FAILED=4
# 地図読込に失敗した。
uint8 ERROR_MAP_LOAD_FAILED=8
```

### triorb_slam_interface/msg/PointArrayStamped.msg
```bash
#==point array（Header付）==
std_msgs/Header header              # header
geometry_msgs/Point[] points        # points array
```

### triorb_slam_interface/msg/Keyframe.msg
```bash
#==Keyframe ID（header付きのint32データ）==
std_msgs/Header header         # header
int32 id                       # keyframe id
```

### triorb_slam_interface/msg/CamerasLandmarkInfo.msg
```bash
#==各カメラの特徴点情報==
std_msgs/Header header            # header
PointArrayStamped[] camera        # points array per camera
```

### triorb_slam_interface/msg/KeyframeArray.msg
```bash
#==Keyframeリスト==
std_msgs/Header header         # header
Keyframe[] keyframes           # keyframes
```

### triorb_slam_interface/msg/PoseDevStamped.msg
```bash
#==姿勢情報（有効フラグ付き）==
std_msgs/Header header              # header
geometry_msgs/Pose pose             # pose array
bool valid                          # valid
```

### triorb_slam_interface/msg/CamerasPose.msg
```bash
#==各カメラの姿勢情報==
std_msgs/Header header         # header
PoseDevStamped[] camera        # pose info
```

### triorb_slam_interface/msg/MapInfo.msg
```bash
string name
string format
uint64 size_bytes
builtin_interfaces/Time modified_at
bool current
string sha256
```

### triorb_slam_interface/msg/TagTransform.msg
```bash
uint32 id       # tag id
bool look       # tag is detected in latest frame
float32 size    # tag size
geometry_msgs/Transform transform # tag pose
```

### triorb_slam_interface/msg/TagslamSettings.msg
```bash
uint16 origin_tag_id           # tag id
float32 origin_tag_size        # side length of the black square [mm]
float32 origin_tag_pos_z       # height of the tag center above the ground [mm]
float32 origin_tag_pos_deg     # angle relative to the ground [deg]
float32 default_tag_size       # side length of the black square (other than origin tag) [mm]
float32 minimum_viewing_angle  # minimum angle between optical axis and tag surface [degree]
uint32 minimum_tag_area        # minimum tag area in pixels^2. Any tags smaller than that are ignored [px*px]
```

## triorb_slam_interface/srv 
### triorb_slam_interface/srv/InitializeMap.srv
```bash
# 地図を初期化 (または既存地図を読み込み) する。初期化時にだけ意味を持つ
# parameter は、この request の parameters_json で指定する。
#
# 空なら新規地図として初期化し、指定すればその地図を読み込む。
string map_path
# init scope 以下の parameter を初期化の前に適用する。
# 形式は set_runtime_parameters と同じ。startup scope の parameter は
# 起動 config でしか設定できないため rejected に入る。
string parameters_json
---
# 初期化に成功したか。
bool success
# 失敗の種類。triorb_common_interface/ErrorCode の定数（成功時は OK）。
uint8 code
# parameter 適用結果の JSON (set_runtime_parameters と同じ形式)。
string parameters_result_json
# 失敗時の理由。成功時は空文字列。
string message
```

### triorb_slam_interface/srv/InitializeTagslam.srv
```bash
TagslamSettings setting
---
bool success
uint8 code  # triorb_common_interface/ErrorCode の定数
string message
```

### triorb_slam_interface/srv/LoadMap.srv
```bash
#==[Service] TagSLAM地図読み込み用==
string map_name
bool is_static
---
bool success
string message
```

### triorb_slam_interface/srv/GetMapFile.srv
```bash
#==地図名を指定し、内容をuint8配列で返答==
string map_name
---
string filename
string content_type
uint8[] content
string sha256
bool success
uint8 code  # triorb_common_interface/ErrorCode の定数
string message
```

### triorb_slam_interface/srv/SetMapFile.srv
```bash
#==SLAM地図データを保存==
string filename
string content_type
uint8[] content
string sha256
bool overwrite
---
bool success
uint8 code  # triorb_common_interface/ErrorCode の定数
string message
string map_name
```

### triorb_slam_interface/srv/ImportMapFile.srv
```bash
#==一時保存したファイルをSLAM地図として取り込む==
# 取り込むファイルの絶対パス（一時保存した場所）
string path
# 保存する地図のファイル名
string filename
# 同じ名前の地図があるとき上書きするか
bool overwrite
---
# 取り込めたか
bool success
# 失敗の種類。triorb_common_interface/ErrorCode の定数（成功時は OK）。
uint8 code
# 失敗時の理由。成功時は空文字列。
string message
# 成功時に保存した地図のファイル名。失敗時は空文字列。
string map_name
```

### triorb_slam_interface/srv/GetMapList.srv
```bash
#==地図一覧を返答==
---
MapInfo[] maps
bool success
uint8 code  # triorb_common_interface/ErrorCode の定数
string message
```

### triorb_slam_interface/srv/GetTagslamSettings.srv
```bash
#==TagSLAMの初期設定を返答==
---
TagslamSettings setting
```

### triorb_slam_interface/srv/GetTagTransformArray.srv
```bash
#==Tag情報一覧取得==
---
TagTransform[] tags
bool success
uint8 code  # triorb_common_interface/ErrorCode の定数
string message
```

# triorb_field_interface 
## triorb_field_interface/msg

# triorb_field_interface 
## triorb_field_interface/msg

### triorb_field_interface/msg/Dummy.msg
```bash
uint8 dummy
```

# triorb_project_interface 
## triorb_project_interface/msg

### triorb_project_interface/msg/Dummy.msg
```bash
uint8 dummy
```

# triorb_drive_interface 
## triorb_drive_interface/msg

### triorb_drive_interface/msg/MotorParams.msg
```bash
#==モーター制御パラメーター==
bool lpf                # Use LPF for driving command filter (False: moving average)
uint8 filter_t          # Command filter time constant (0-200)[ms]
uint8 pos_p_gain        # Position loop gain (1-50)[Hz]
uint16 speed_p_gain     # speed loop gain (1-500) [Hz]
uint16 speed_i_gain     # speed loop integral time constant (1-10000) [0.01ms]
uint16 torque_filter    # torque filter (0-4700) [Hz]
uint8 speed_ff          # speed feed-forward (0-100) [%]
uint8 stiffness         # machine stiffness selection (0-15)
```

### triorb_drive_interface/msg/RobotParams.msg
```bash
#==ロボット固有の移動パラメータ情報==
std_msgs/Header header      # Header
TriorbVel3 vel_max          # 最大速度
TriorbVel3 vel_min          # 最小速度
```

### triorb_drive_interface/msg/TriorbRunState.msg
```bash
#==自律移動pkgの状態通知トピック==
TriorbPos3 goal_pos     # Latest goal position
uint8 state             # Navigate state
float32 cap_vxy         # Capability of velocity xy [m/s]
float32 cap_vw          # Capability of velocity w  [rad/s]

#---state values---
# 0: stand by ( No topic subscribed or subscribe /drive/stop )
# 1: navigating now
# 2: pause ( Subscribe /drive/pause )
# 3: success ( Success navigation. )
# 4: failed ( Failed navigation. Mostly lost. )
# 5: leave goal ( Success navigation. But, leave from goal_pos. )
```

### triorb_drive_interface/msg/TriorbSpeed.msg
```bash
#==加減速時間・速度の設定==
uint32 acc  # Acceleration time [ms]
uint32 dec  # Deceleration time [ms]
float32 xy  # Translation velocity [m/s]
float32 w   # Rotation speed [rad/s]
```

### triorb_drive_interface/msg/MotorStatus.msg
```bash
#==モーターステータス==
std_msgs/Header header      # Timestamp
uint16 last_error_value     # Last motor alert flag
uint8 last_error_motor      # Motor ID of the last alert
float32 voltage             # Mains voltage observed by the motor driver
uint16 state                # Operating state of each motor (bit flag)
float32 power               # Power consumption of each motor (W)

#---Operating state of each motor (bit flag)---
# 0x8000: Remote control Y button
# 0x4000: Remote control B button
# 0x2000: Remote control A button
# 0x1000: Remote control X button
# 0x0800: Rotating
# 0x0400: Position control complete
# 0x0200: Excitation in progress
# 0x0100: Motor status acquired successfully
```

### triorb_drive_interface/msg/TriorbRunVel3Stamped.msg
```bash
#==速度指示による移動==
std_msgs/Header header  # Header
TriorbSpeed speed       # Configure of moving
TriorbVel3 velocity     # Target velocities
uint32 lifetime_ms      # Lifetime for moving
```

`lifetime_ms` は `TriorbRunVel3` と同じく、受信側が速度指令を受理してからの有効期間 [ms] です。
0は未指定（受信側の既定設定を使用）です。期限監視と停止処理は受信側で実装する必要があります。
`header.stamp` からの経過時間を判定するフィールドではありません。

### triorb_drive_interface/msg/Route.msg
```bash
#==自律移動経路==
uint32 id               # ID
string name             # Name
TriorbPos3[] waypoint   # Waypoints
```

### triorb_drive_interface/msg/TriorbAlignPos3.msg
```bash
uint16[] marker_id          # 位置合わせ原点とするマーカーのID
float32[] marker_size       # マーカーのサイズ
TriorbPos3[] position       # 原点に対する相対位置決め位置姿勢
TriorbSpeed speed           # 移動速度
TriorbRunSetting setting    # 走行設定
```

### triorb_drive_interface/msg/TriorbSetPos3.msg
```bash
#==目標位置・姿勢指示による移動==
uint32 request_id           # Unique request ID copied to TriorbRunResult (0: downstream assigns)
TriorbRunPos3 pos           # Goal position
TriorbRunSetting setting    # Configure of navigation
```

### triorb_drive_interface/msg/TriorbPos3.msg
```bash
#==平面内の位置・姿勢==
float32 x       # [m]
float32 y       # [m]
float32 deg     # [deg]
```

### triorb_drive_interface/msg/TriorbRunResultStamped.msg
```bash
#==自律移動結果==
std_msgs/Header header      # Header
uint32 request_id           # Request ID copied from TriorbSetPos3
bool success                # Moving result (true: Compleat, false: Feild)
uint8 info                  # Moving result info ( substitution NAVIGATE_RESULT )
TriorbPos3 position         # Last robot position
```

### triorb_drive_interface/msg/TriorbRunResult.msg
```bash
#==自律移動結果==
uint32 request_id           # Request ID copied from TriorbSetPos3
bool success                # Moving result (true: Compleat, false: Feild)
uint8 info                  # Moving result info ( substitution NAVIGATE_RESULT )
TriorbPos3 position         # Last robot position

#---Moving result info---
# 0: TIMEOUT_FAILED（タイムアウト）
# 1: HALF_TIMEOUT
# 2: TRANSFORM_FAILED
# 3: NO_CHANGE_TIMESTAMP
# 4: FORCE_STOP（/drive/stopなどで強制停止）
# 5: NAVIGATION_FAILED
# 6: NAVIGATION_SUCCESS
# 7: PROGRESS
# 8: FORCE_SUCCESS（force success指示）
# 9: LOST_FAILED（ロスト判定）
# 255: REJECT（移動中に来た指示や不正引数を拒否）
```

### triorb_drive_interface/msg/PathSetting.msg
```bash
#==障害物マップを利用した経路生成(when param=0, default value is used)==
TriorbPos3 start          # start position -> 現在位置を取得すればよい？
TriorbPos3 goal           # Goal position
float32 robot_w           # robot width  ( luggage width )  (default=0.5)
float32 robot_h           # robot height ( luggage height ) (default=0.5)
uint8 down_sample_rate    # image reduction size   (default=1)
float32 xy_reso           # m/px in obstacle map   (default=0.01)
float32 theta_reso        # minimum rotation [deg] (default=360/64)
float32 lam               # param (default=1.0)
float32 r                 # param (default=1.0/6.5)
float32 epsilon           # param (default=0.05)
```

### triorb_drive_interface/msg/TriorbRunPos3.msg
```bash
#==相対位置・姿勢指示による移動==
TriorbSpeed speed       # Configure of moving
TriorbPos3 position     # Target position
```

### triorb_drive_interface/msg/TriorbRunVel3.msg
```bash
#==速度指示による移動==
TriorbSpeed speed       # Configure of moving
TriorbVel3 velocity     # Target velocities

# 受信側がこの速度指令を受理してからの有効期間 [ms]
# 有効期間内に次の速度指令を受理しなければ、受信側で停止する
# 0: 未指定（受信側の既定のライフタイム設定を使用）
uint32 lifetime_ms
```

`lifetime_ms` による期限監視と停止処理は受信側で実装する必要があります。
送信時刻からの経過時間を判定するフィールドではありません。

### triorb_drive_interface/msg/TriorbStop.msg

停止要求の送信時刻と送信元ノード名を伝えるメッセージです。

```text
# 停止要求の送信時刻
builtin_interfaces/Time stamp

# この停止要求をpublishしたノード名
string source_node
```

### triorb_drive_interface/msg/TriorbVel3.msg
```bash
#==平面内の移動速度設定==
float32 vx      # Velocity vector along X axis [m/s]
float32 vy      # Velocity vector along Y axis [m/s]
float32 vw      # Rotation velocity vector around the Z axis [rad/s]
```

### triorb_drive_interface/msg/TriorbRunSetting.msg
```bash
#==自律移動の位置決め設定==
# TF source used for localization
uint32 TF_SOURCE_UNSPECIFIED=0
uint32 TF_SOURCE_LICAMSLAM=1
uint32 TF_SOURCE_TAGSLAM=2
uint32 TF_SOURCE_COLLAB=3

float32 tx                  # Target error in X-axis direction [±m]
float32 ty                  # Target error in Y-axis direction [±m].
float32 tr                  # Target error in rotation [±deg].
uint8 force                 # Target force level
uint8 gain_no               # Number of gain type (not set:0, basic:1)
uint32 timeout_ms           # Timeout (in ms) for the operation to complete (set:0, disable)
uint8[] disable_camera_idx  # Camera Index to be excluded from robot pose estimation
uint32 tf_source            # TF source used for localization
```

### triorb_drive_interface/msg/TriorbPos3Stamped.msg
```bash
#==平面内の位置・姿勢==
std_msgs/Header header  # Header
float32 x               # [m]
float32 y               # [m]
float32 deg             # [deg]
```

### triorb_drive_interface/msg/DriveGains.msg
```bash
#==自律移動のゲインパラメーター==
float32 xy_p    # translation P gain
float32 xy_i    # translation I gain (0 recommended)
float32 xy_d    # translation D gain
float32 w_p     # rotation P gain
float32 w_i     # rotation I gain (0 recommended)
float32 w_d     # rotation D gain
```

### triorb_drive_interface/msg/TriorbSetPath.msg
```bash
TriorbSetPos3[] path
```

## triorb_drive_interface/action

### triorb_drive_interface/action/TriorbSetPath.action
```bash
#==[Action] Waypointリストを入力、途中経過を通知、完了ステータスを返却===
TriorbSetPos3[] path     # List of waypoints and movement control values for each waypoint
---
TriorbRunResult result   # Result of completion of movement to final destination
---
uint32 way_idx           # Index of waypoint currently moving
TriorbPos3 now           # Current robot position
```

## triorb_drive_interface/srv

### triorb_drive_interface/srv/GetRoute.srv
```bash
#==[Service] 現在の自律移動経路を取得==
std_msgs/Empty request
---
Route[] result
```

### triorb_drive_interface/srv/MotorParams.srv
```bash
#==[Service] モーターパラメーターを取得==
std_msgs/Empty request
---
MotorParams result
```

### triorb_drive_interface/srv/TriorbRunLifter.srv
```bash
# Execute one lifter command and wait for the lifter operation to finish.

# Stop the lifter immediately.
uint16 COMMAND_STOP=0
# Raise the lifter.
uint16 COMMAND_UP=1
# Lower the lifter.
uint16 COMMAND_DOWN=2
# Move the lifter to its middle position.
uint16 COMMAND_MIDDLE=3

# @ros-openapi: enum=closed
# Lifter command. Use one of the COMMAND_* constants defined above.
uint16 command
---
# True when the lifter command completed successfully.
bool success
# Failure kind: a triorb_common_interface/ErrorCode constant (OK when success is true).
uint8 code
# Human-readable completion or error details.
string message
```

### triorb_drive_interface/srv/TriorbRunPos3.srv
```bash
#==[Service] 相対位置・姿勢指示による移動と結果の取得==
TriorbRunPos3 request
---
std_msgs/Header header
uint8 result
```

### triorb_drive_interface/srv/TriorbGetVel3.srv
```bash
#==[Service] 速度の取得==
std_msgs/Empty request
---
TriorbVel3 vel
```

### triorb_drive_interface/srv/TriorbRunVel3.srv
```bash
#==[Service] 速度指示による移動と結果の取得==
TriorbRunVel3 request
---
std_msgs/Header header
uint8 result
```

### triorb_drive_interface/srv/TriorbSetPos3.srv
```bash
#==[Service] 目標位置・姿勢指示による移動と結果の取得==
TriorbSetPos3 pos
---
TriorbRunResult result
```

### triorb_drive_interface/srv/MotorStatus.srv
```bash
#==[Service] モーターステータスを取得==
std_msgs/Empty request
---
MotorStatus result
```

### triorb_drive_interface/srv/GetPath.srv
```bash
#==[Service] 経由点及び経路生成設定を入力、生成された経由点を取得==
TriorbPos3[] waypoint
uint8 dilation_k_size
uint8 gauss_k_size
float32 sigma
---
TriorbPos3[] result
```

### triorb_drive_interface/srv/GetPos3Stamped.srv
```bash
# DRAFT: get the latest planar robot pose cached by the server.
---
TriorbPos3Stamped pose
bool success
uint8 code  # triorb_common_interface/ErrorCode constant (OK when success is true)
string message
```

# triorb_static_interface 
## triorb_static_interface/msg

### triorb_static_interface/msg/SettingROS.msg
```bash
#==ROS2環境==
bool ros_localhost_only # ROS_LOCALHOST_ONLY
uint16 ros_domain_id # ROS_DOMAIN_ID
string ros_prefix # ROS_PREFIX
```

### triorb_static_interface/msg/SettingSSID.msg
```bash
#==無線LAN設定==
string ssid # Wi-Fi SSID name
string passphrase # Wi-Fi passphrase
string security # Wi-Fi security type
uint8 signal # Signal strength (0-100)
```

### triorb_static_interface/msg/RobotStatus.msg
```bash
#==ロボットの状態==
std_msgs/Header header  # timestamp
float32 voltage         # main power supply voltage
uint16 btns             # Remote control operation status (bit flag)
uint16 state            # Robot operation state (bit flag)
uint16 error            # Error status of the robot (bit flag)
float32 battery         # Battery level (0.0 - 1.0)
string collab_id        # collab group id (empty: no group)
bool manual_mode        # enable manual drive
bool auto_mode          # enable auto drive

#---Remote control operation status (bit flag)---
# 0x8000: Remote control Y button
# 0x4000: Remote control B button
# 0x2000: Remote control A button
# 0x1000: Remote control X button

#---Robot operation state (bit flag)---
# 0x8000: Motor is being excited
# 0x4000: Accepting move instruction (not implemented)
# 0x2000: Moving
# 0x1000: Self-position recognition in progress
# 0x0800: Generating map (not implemented)
# 0x0400: During anti-collision control (option)
# 0x0200: Position control move completed
# 0x0100: Stopped due to anti-collision control (option)
# 0x0010: Emergency stop is working
# 0x0001: Status obtained successfully

#---Error status of the robot (bit flag)---
# 0x8000: Motor connection error
# 0x4000: IMU and distance sensor connection error
# 0x2000: Camera connection error
# 0x1000: Main power supply voltage abnormal
# 0x0001: Control ECU connection error
```

### triorb_static_interface/msg/NodeInfo.msg
```bash
#==ROS2ノードの状態==
string name # Node name
string state # Node state ( sleep | wakeup | awake )
```

### triorb_static_interface/msg/ClockSync.msg
```bash
#==時計同期のためのメッセージ==
std_msgs/Header header1     # Header 1
std_msgs/Header header2     # Header 2
```

### triorb_static_interface/msg/StringList.msg
```bash
string[] strings
```

### triorb_static_interface/msg/SettingIPv4.msg
```bash
#==TCP/IPv4==
string device # device name
string method # device mode: auto | manual | shared | disabled
uint8[] address # IP address
uint8 mask # Subnet mask
uint8[] gateway # Default gateway address
uint8[] mac # Hardware address
```

### triorb_static_interface/msg/HostStatus.msg
```bash
#==ホストコンピューターのモニター==
std_msgs/Header header      # Timestamp
float32 memory_percent      # Memory usage
float32 cpu_percent         # CPU usage
float32 host_temperature    # Temperature of the host computer
string wlan_ssid            # SSID of the access point
uint8 wlan_signal           # Signal strength of the access point 
uint32 wlan_freq            # Communication speed of the access point
float32 ping                # Ping speed to the default gateway
uint8[] gateway             # Address of the default gateway
```

### triorb_static_interface/msg/RobotError.msg
```bash
#==One error or warning entry==
# Mirrors triorb.system.v1.RobotError (triorb-system-core common.proto).
# Shared by /system/errors and /system/warnings (the warnings API reuses this type).
std_msgs/Header header      # Timestamp
uint32 error_code           # error (or warning) code
string message              # human-readable description
```

### triorb_static_interface/msg/IpAddress.msg
```bash
#==Assigned IP address==
# Mirrors triorb.system.v1.IpAddress (triorb-system-core hostinfo.proto)
string address      # textual form, e.g. "192.168.1.10" or "fe80::1"
uint8 prefix_length # network prefix length, e.g. 24 (IPv4) / 64 (IPv6)
```

### triorb_static_interface/msg/NetworkInterface.msg
```bash
#==Network interface information==
# Mirrors triorb.system.v1.NetworkInterface (triorb-system-core hostinfo.proto)
string name                  # interface name, e.g. "eth0"
bool is_up                   # administrative/link state (IFF_UP)
bool is_loopback             # IFF_LOOPBACK
IpAddress[] ipv4_addresses   # assigned IPv4 addresses
IpAddress[] ipv6_addresses   # assigned IPv6 addresses
```

### triorb_static_interface/msg/DiskUsage.msg
```bash
#==Disk usage==
# Mirrors triorb.system.v1.DiskUsage (triorb-system-core system.proto)
string path         # mount point
uint64 total_bytes  # total capacity in bytes
uint64 used_bytes   # used capacity in bytes
```

### triorb_static_interface/msg/PackageVersion.msg
```bash
#==Software package version==
# Mirrors triorb.system.v1.PackageVersion (triorb-system-core common.proto)
string name     # package name
string version  # installed / requested version
```

### triorb_static_interface/msg/PackageVersions.msg
```bash
# Selectable versions returned for one software package.
string name
string[] versions
```

### triorb_static_interface/msg/PackageUpdate.msg
```bash
#==Selectable versions of a software package==
# Mirrors triorb.system.v1.PackageUpdate (triorb-system-core system.proto)
string name         # package name
string[] versions   # selectable versions
```

### triorb_static_interface/msg/ConnectionProfile.msg
```bash
#==NetworkManager connection profile==
# Mirrors triorb.system.v1.ConnectionProfile (triorb-system-core network.proto)
string id         # connection id (NetworkManager "NAME")
string type       # e.g. "802-3-ethernet", "802-11-wireless"
string device     # bound device, "" if none
bool active       # currently active
bool autoconnect  # autoconnect enabled
string ssid       # SSID when type is "802-11-wireless", "" otherwise
```

### triorb_static_interface/msg/HotspotConfig.msg
```bash
#==Hotspot configuration==
# Mirrors triorb.system.v1.HotspotConfig (triorb-system-core network.proto)
string ssid          # hotspot SSID
string password      # write-only: accepted in requests, never populated in responses
string band          # "2.4GHz" | "5GHz" ("" = backend default)
uint16 channel       # 0 = automatic
string ipv4_address  # gateway address of the hotspot subnet
bool enabled         # hotspot enabled
```

### triorb_static_interface/msg/EthernetConfig.msg
```bash
# NetworkManager connection ID of this Ethernet profile. Empty on create unless replacing a known profile.
string connection_id
# OS network interface name, for example eth0. Empty means the service may choose a default wired interface.
string interface_name
# True when NetworkManager may auto-connect this profile.
bool autoconnect
# Auto-connect priority. Higher values are preferred.
int32 priority
# On set: true runs `nmcli connection up`; false runs `nmcli connection down`. Defaults to true.
# On get (GetEthernetConfig): reports whether the profile is currently active.
bool up true
# IPv4 settings of this profile.
IPv4Config ipv4
```

### triorb_static_interface/msg/WifiNetwork.msg
```bash
#==One Wi-Fi scan result==
# Mirrors triorb.system.v1.WifiNetwork (triorb-system-core network.proto)
string ssid            # SSID
string bssid           # BSSID (AP MAC address)
uint8 signal_strength  # 0..100
string security        # e.g. "WPA2", "" = open
uint32 frequency_mhz   # channel frequency [MHz]
bool in_use            # currently connected AP
```

### triorb_static_interface/msg/WifiConfig.msg
```bash
#==Wi-Fi (station) connection configuration==
# Mirrors triorb.system.v1.WifiConfig (triorb-system-core network.proto)
string ssid          # SSID to connect to
string password      # write-only: accepted in requests, never populated in responses
bool autoconnect     # autoconnect enabled
string ipv4_method   # "auto" (DHCP) | "manual" (static)
string ipv4_address  # static only
uint8 ipv4_prefix    # static only, network prefix length
string ipv4_gateway  # static only
string[] dns         # static only
bool connected       # connection state (read-only in config set; changed via SetWifiConnect /network/wifi/connect/toggle)
```

## triorb_static_interface/action

### triorb_static_interface/action/ApplyUpdates.action
```bash
#==[Action] Upgrade software packages==
# GUI API: POST /system/upgrade -> ROS 2 action /system/upgrade
# The action server calls triorb-system-cored SystemService.Upgrade
# (gRPC server streaming): FEEDBACK events -> feedback, the final RESULT event -> result.
# Goal is empty: the target package set is decided by the daemon.
---
bool success    # result of the upgrade
uint8 code      # triorb_common_interface/ErrorCode constant (OK when success is true)
string message  # human-readable result / error detail
---
string message  # progress message
```

## triorb_static_interface/srv


### triorb_static_interface/srv/GetImage.srv
```bash
#==[Service] 画像の取得==
std_msgs/Empty request
---
sensor_msgs/Image image
```

### triorb_static_interface/srv/SettingSSID.srv
```bash
#==[Service] 無線LAN設定の取得==
std_msgs/Empty request
---
SettingSSID[] result
```

### triorb_static_interface/srv/NodeInfo.srv
```bash
#==[Service] ROS2ノード情報の取得==
std_msgs/Empty request
---
NodeInfo[] result
```

### triorb_static_interface/srv/GetString.srv
```bash
#==[Service] 文字列の取得==
std_msgs/Empty request
---
string result
```

### triorb_static_interface/srv/SettingIPv4.srv
```bash
#==[Service] TCP/IPv4設定の取得==
std_msgs/Empty request
---
SettingIPv4[] result
```

### triorb_static_interface/srv/SettingROS.srv
```bash
#==[Service] ROS2環境設定の取得==
std_msgs/Empty request
---
SettingROS result
```

### triorb_static_interface/srv/ErrorList.srv
```bash
#==[Service] エラー一覧の取得==
std_msgs/Empty request
---
RobotError[] errors
```

### triorb_static_interface/srv/GetStringList.srv
```bash
#==[Service] 文字列リストの取得==
std_msgs/Empty request
---
string[] result
```

### triorb_static_interface/srv/SetString.srv
```bash
#==[Service] 文字列の入力==
string[] request
---
string result
```

### triorb_static_interface/srv/SetImage.srv
```bash
#==[Service] 画像の入力==
sensor_msgs/Image image
---
string result
```

### triorb_static_interface/srv/HostInfo.srv
```bash
#==[Service] Get host information (hostname / IP addresses)==
# GUI API: GET /network/host -> ROS 2 service /network/host/info
# The service server node calls triorb-system-cored GetHostInfo
# (gRPC over UDS, triorb.system.v1.HostInfoService) and relays the result.
std_msgs/Empty request
---
# True when the query completed successfully.
# false if the gRPC call to triorb-system-cored failed.
bool success
# Failure kind: a triorb_common_interface/ErrorCode constant (OK when success is true).
uint8 code
# Human-readable completion or error details.
# Empty when success is true; error detail when success is false.
string message
# Host name of this robot.
string hostname
# Network interfaces and their runtime configuration.
# All interfaces are included, loopback included.
NetworkInterface[] interfaces
```

### triorb_static_interface/srv/GetHealth.srv
```bash
#==[Service] Health check==
# GUI API: GET /system/health -> ROS 2 service /system/health/check
# Backend: triorb-system-cored SystemService.GetHealth (gRPC over UDS)
---
std_msgs/Header header  # stamp = now, frame_id = "system"
bool success            # false if the request could not be completed
uint8 code              # triorb_common_interface/ErrorCode constant (OK when success is true)
string message          # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/ErrorAppend.srv
```bash
#==[Service] Append an error or warning==
# GUI API: POST /system/errors   -> ROS 2 service /system/errors/append
#          POST /system/warnings -> ROS 2 service /system/warnings/append
# Backend: triorb-system-cored SystemService.AppendError / AppendWarning
# Request fields match one RobotError element (field name error_code is shared with warnings).
std_msgs/Header header  # Timestamp
uint32 error_code       # error (or warning) code
string message          # human-readable description
---
bool success            # false if the entry could not be appended
string message          # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/GetLicense.srv
```bash
#==[Service] Get license information==
# GUI API: GET /system/license -> ROS 2 service /system/license/get
# Backend: triorb-system-cored SystemService.GetLicense
# Until license-server integration lands, name is a temporary system name
# and key is generated locally.
---
string name  # license (system) name
string key   # license key
bool success    # false if the request could not be completed
uint8 code      # triorb_common_interface/ErrorCode constant (OK when success is true)
string message  # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/SetLicense.srv
```bash
#==[Service] Activate license==
# GUI API: POST /system/license/activate -> ROS 2 service /system/license/set
# Backend: triorb-system-cored SystemService.ActivateLicense
string name                  # requested license name (licensee)
PackageVersion[] packages    # retained for compatibility; ignored in v2.0.0
string token                 # signed offline license token; empty requests online activation
---
bool success                 # false if activation failed
uint8 code                   # triorb_common_interface/ErrorCode constant (OK when success is true)
string message               # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/SetScalarString.srv
```bash
#==[Service] Generic command with one string argument==
# Shared by:
#   POST   /system/shutdown                     -> /system/shutdown            (request: "" | "now" | "-r now" | "-f")
#   DELETE /network/config/{connection_id}      -> /network/config/delete      (request: connection_id)
#   DELETE /network/wifi/known-networks/{ssid}  -> /network/wifi/details/delete (request: ssid)
# Backend: triorb-system-cored SystemService.Shutdown /
#          NetworkService.DeleteConnection / ForgetWifiNetwork
string request  # scalar string argument (meaning depends on the service name)
---
string result   # result string
```

### triorb_static_interface/srv/GetResources.srv
```bash
#==[Service] Get system resource usage==
# GUI API: GET /system/resources -> ROS 2 service /system/resources/get
# Backend: triorb-system-cored SystemService.GetResources
---
std_msgs/Header header           # snapshot timestamp
float64 cpu_percent              # 0..100, all cores aggregated
float64 cpu_temperature_celsius  # 0 when unavailable
float64 gpu_percent              # 0 when unavailable
float64 gpu_temperature_celsius  # 0 when unavailable
float64 memory_percent           # 0..100
uint64 memory_total_bytes        # total physical memory
uint64 memory_used_bytes         # used physical memory
DiskUsage[] disks                # per mount point
bool success                     # false if the snapshot could not be taken
uint8 code                       # triorb_common_interface/ErrorCode constant (OK when success is true)
string message                   # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/GetRos2DdsXml.srv
```bash
#==[Service] Get DDS configuration XML==
# GUI API: GET /system/config/ros2/dds -> ROS 2 service /system/config/ros2/dds/get
# Backend: triorb-system-cored SystemService.GetRos2DdsConfig
---
string path  # persisted file path (set even when the file is absent)
string xml   # verbatim file content ("" when absent)
bool success    # false if the request could not be completed
uint8 code      # triorb_common_interface/ErrorCode constant (OK when success is true)
string message  # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/SetRos2DdsXml.srv
```bash
#==[Service] Set DDS configuration XML==
# GUI API: PUT /system/config/ros2/dds -> ROS 2 service /system/config/ros2/dds/set
# Backend: triorb-system-cored SystemService.SetRos2DdsConfig
# The XML is not schema-validated (RMW-dependent). May require /system/restart to apply.
string xml      # verbatim file content; the daemon decides the path
---
bool success    # false if the content could not be persisted
uint8 code      # triorb_common_interface/ErrorCode constant (OK when success is true)
string message  # error detail when success is false; may contain a short note on success
string path     # where the content was persisted
```

### triorb_static_interface/srv/GetRos2DomainId.srv
```bash
#==[Service] Get ROS_DOMAIN_ID==
# GUI API: GET /system/config/ros2/domain_id -> ROS 2 service /system/config/ros2/domain_id/get
# Backend: triorb-system-cored SystemService.GetRos2DomainId
---
uint16 data  # persisted ROS_DOMAIN_ID (0..232)
bool success    # false if the request could not be completed
uint8 code      # triorb_common_interface/ErrorCode constant (OK when success is true)
string message  # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/SetRos2DomainId.srv
```bash
#==[Service] Set ROS_DOMAIN_ID==
# GUI API: PUT /system/config/ros2/domain_id -> ROS 2 service /system/config/ros2/domain_id/set
# Backend: triorb-system-cored SystemService.SetRos2DomainId
# May require /system/restart to apply.
uint16 data     # ROS_DOMAIN_ID (0..232)
---
bool success    # false if the value was rejected or could not be persisted
uint8 code      # triorb_common_interface/ErrorCode constant (OK when success is true)
string message  # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/GetRos2LocalhostOnly.srv
```bash
#==[Service] Get ROS_LOCALHOST_ONLY==
# GUI API: GET /system/config/ros2/localhost_only -> ROS 2 service /system/config/ros2/localhost_only/get
# Backend: triorb-system-cored SystemService.GetRos2LocalhostOnly
---
uint8 data  # persisted ROS_LOCALHOST_ONLY equivalent (0 | 1)
bool success    # false if the request could not be completed
uint8 code      # triorb_common_interface/ErrorCode constant (OK when success is true)
string message  # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/SetRos2LocalhostOnly.srv
```bash
#==[Service] Set ROS_LOCALHOST_ONLY==
# GUI API: PUT /system/config/ros2/localhost_only -> ROS 2 service /system/config/ros2/localhost_only/set
# Backend: triorb-system-cored SystemService.SetRos2LocalhostOnly
# May require /system/restart to apply.
uint8 data      # ROS_LOCALHOST_ONLY equivalent (0 | 1)
---
bool success    # false if the value was rejected or could not be persisted
uint8 code      # triorb_common_interface/ErrorCode constant (OK when success is true)
string message  # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/GetRos2Namespace.srv
```bash
#==[Service] Get ROS namespace==
# GUI API: GET /system/config/ros2/namespace -> ROS 2 service /system/config/ros2/namespace/get
# Backend: triorb-system-cored SystemService.GetRos2Namespace
---
string data  # persisted ROS namespace ("" = no extra namespace)
bool success    # false if the request could not be completed
uint8 code      # triorb_common_interface/ErrorCode constant (OK when success is true)
string message  # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/SetRos2Namespace.srv
```bash
#==[Service] Set ROS namespace==
# GUI API: PUT /system/config/ros2/namespace -> ROS 2 service /system/config/ros2/namespace/set
# Backend: triorb-system-cored SystemService.SetRos2Namespace
# Unrelated to the DDS XML. May require /system/restart to apply.
string data     # ROS namespace ("" allowed; validated as a ROS namespace)
---
bool success    # false if the value was rejected or could not be persisted
uint8 code      # triorb_common_interface/ErrorCode constant (OK when success is true)
string message  # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/GetMqttBroker.srv
```bash
#==[Service] Get MQTT broker (Fleet Management System endpoint)==
# GUI API: GET /system/config/mqtt/broker -> ROS 2 service /system/config/mqtt/broker/get
# Backend: triorb-system-cored SystemService.GetMqttBroker
# The GUI persists the FMS MQTT broker address here so it can be restored after a restart.
---
string host  # persisted MQTT broker host: IPv4 literal or hostname ("" = not configured)
uint16 port  # persisted MQTT broker TCP port (typical 1883 / 8883)
bool success    # false if the request could not be completed
uint8 code      # triorb_common_interface/ErrorCode constant (OK when success is true)
string message  # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/SetMqttBroker.srv
```bash
#==[Service] Set MQTT broker (Fleet Management System endpoint)==
# GUI API: PUT /system/config/mqtt/broker -> ROS 2 service /system/config/mqtt/broker/set
# Backend: triorb-system-cored SystemService.SetMqttBroker
# Only persists the value; nothing reconnects. Clients read it back via GetMqttBroker.
string host     # MQTT broker host: IPv4 literal or hostname ("" clears the setting)
uint16 port     # MQTT broker TCP port (0 = default 1883)
---
bool success    # false if the value was rejected or could not be persisted
uint8 code      # triorb_common_interface/ErrorCode constant (OK when success is true)
string message  # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/GetAvailableVersions.srv
```bash
#==[Service] Get selectable package versions==
# GUI API: GET /system/update -> ROS 2 service /system/update/get
# Backend: triorb-system-cored SystemService.GetAvailableUpdates
# Queries the update server (index refresh + candidate list; not apt itself).
---
PackageUpdate[] packages  # per package: name and selectable versions
bool success              # false if the update server could not be queried
uint8 code                # triorb_common_interface/ErrorCode constant (OK when success is true)
string message            # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/GetUpgradeStatus.srv
```bash
# Read the current or most recent host update without an action goal ID.
---
string phase           # idle, preparing, switching, committed (succeeded), failed, cancelled, rolled_back, or recovery_failed
string release         # target release of the current or latest update (empty when idle)
string active_release  # last release committed by the updater (empty if none)
string error           # update failure reason, if available (including when rollback also fails)
string rollback_error  # rollback failure reason when phase is recovery_failed
bool success           # whether the status query succeeded
uint8 code             # triorb_common_interface/ErrorCode constant (OK when success is true)
string message         # status query error details when success is false
bool cancel_requested  # true after a cancel request is accepted during preparation, false after the update ends
```

### triorb_static_interface/srv/GetPackageVersions.srv
```bash
#==[Service] Get installed package versions==
# GUI API: GET /system/version -> ROS 2 service /system/version/get
# Backend: triorb-system-cored SystemService.GetVersion
---
PackageVersion[] packages  # currently installed software package versions
bool success               # false if the request could not be completed
uint8 code                 # triorb_common_interface/ErrorCode constant (OK when success is true)
string message             # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/UploadCertificate.srv
```bash
#==[Service] Upload network certificate==
# GUI API: POST /network/certificate/upload -> ROS 2 service /network/certificate/upload
# Backend: triorb-system-cored NetworkService.UploadCertificate
string filename      # basename only; path separators are rejected
string content_type  # e.g. "application/x-pem-file"
uint8[] content      # file content
string cert_type     # e.g. "ca", "client"
string sha256        # optional lowercase hex digest; verified if set
bool overwrite       # false -> refuse to replace an existing file
---
bool success         # false if the file was rejected or could not be stored
uint8 code           # triorb_common_interface/ErrorCode constant (OK when success is true)
string message       # error detail when success is false; may contain a short note on success
string stored_path   # where the file was stored
string filename      # stored basename
string cert_type     # stored certificate type
```

### triorb_static_interface/srv/GetNetworkConfig.srv
```bash
#==[Service] Get network configuration list==
# GUI API: GET /network/config -> ROS 2 service /network/config/get
# Backend: triorb-system-cored NetworkService.GetNetworkConfig
---
ConnectionProfile[] connections  # all NetworkManager connection profiles
HotspotConfig hotspot            # hotspot configuration (password is always empty)
bool success                     # false if the configuration could not be read
uint8 code                       # triorb_common_interface/ErrorCode constant (OK when success is true)
string message                   # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/SetHotspotConfig.srv
```bash
#==[Service] Set hotspot configuration==
# GUI API: PUT /network/hotspot/config -> ROS 2 service /network/hotspot/config/set
# Backend: triorb-system-cored NetworkService.SetHotspotConfig
# Applies the configuration to NetworkManager.
HotspotConfig config  # desired hotspot configuration (password is write-only)
---
bool success          # false if the configuration was rejected or could not be applied
uint8 code            # triorb_common_interface/ErrorCode constant (OK when success is true)
string message        # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/GetWifiList.srv
```bash
#==[Service] Scan nearby Wi-Fi networks==
# GUI API: GET /network/wifi/scan -> ROS 2 service /network/wifi/scan
# Backend: triorb-system-cored NetworkService.ScanWifi
---
WifiNetwork[] networks  # nearby SSIDs
bool success            # false if the scan failed
uint8 code              # triorb_common_interface/ErrorCode constant (OK when success is true)
string message          # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/SetWifiConfig.srv
```bash
#==[Service] Set Wi-Fi (station) connection configuration==
# GUI API: PUT /network/wifi/config -> ROS 2 service /network/wifi/config/set
# Backend: triorb-system-cored NetworkService.SetWifiConfig
# Connecting / disconnecting is SetWifiConnect (/network/wifi/connect/toggle).
WifiConfig config  # desired Wi-Fi configuration (password is write-only)
---
bool success       # false if the configuration was rejected or could not be applied
uint8 code         # triorb_common_interface/ErrorCode constant (OK when success is true)
string message     # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/SetWifiConnect.srv
```bash
#==[Service] Connect or disconnect a saved Wi-Fi network==
# GUI API: PUT /network/wifi/connect/{ssid} -> ROS 2 service /network/wifi/connect/toggle
# Backend: triorb-system-cored NetworkService.SetWifiConnect
# The backend resolves the SSID to the matching NetworkManager profile
# (profile names and SSIDs may differ) and activates / deactivates it.
string ssid     # SSID of the saved profile; "" toggles the Wi-Fi device instead (NetworkManager autoconnect decides the profile)
bool connected  # true -> connect, false -> disconnect
---
bool success    # false if the SSID is unknown or NetworkManager rejected the request
uint8 code      # triorb_common_interface/ErrorCode constant (OK when success is true)
string message  # error detail when success is false; may contain a short note on success
```

### triorb_static_interface/srv/SetEthernetConfig.srv
```bash
#==[Service] Set Ethernet connection profile==
# GUI API: PUT /network/ethernet/config -> ROS 2 service /network/ethernet/config/set
# Backend: triorb-system-cored NetworkService.SetEthernetConfig
# Read the saved profile back with GetEthernetConfig (/network/ethernet/config/get).
# Ethernet profile to create or update in NetworkManager.
EthernetConfig config
---
# True when the Ethernet profile was created or updated successfully.
bool success
# Failure kind: a triorb_common_interface/ErrorCode constant (OK when success is true).
uint8 code
# Human-readable completion or error details.
string message
# NetworkManager connection ID of the resulting Ethernet profile.
string connection_id
```

### triorb_static_interface/srv/GetEthernetConfig.srv
```bash
#==[Service] Get a saved Ethernet connection profile==
# GUI API: GET /network/ethernet/config/{connection_id} -> ROS 2 service /network/ethernet/config/get
# Backend: triorb-system-cored NetworkService.GetEthernetConfig
# Read-only counterpart of SetEthernetConfig: returns the saved profile in the same
# EthernetConfig shape so a client can edit it and send it back to /network/ethernet/config/set.
# NetworkManager connection ID of the Ethernet profile to read.
# Same value as GetNetworkConfig connections[].id and SetEthernetConfig response connection_id.
# Must not be empty: an empty ID is rejected by the service (the profile is not derived from the interface).
string connection_id
---
# Saved profile. Only valid when success is true.
# `up` reports whether the profile is currently active (read-only here; it is a command on set).
EthernetConfig config
# True when the profile exists, is an Ethernet profile, and could be read.
# False when the connection_id is unknown, the profile is not an Ethernet profile, or NetworkManager could not be queried.
bool success
# Failure kind: a triorb_common_interface/ErrorCode constant (OK when success is true).
uint8 code
# Human-readable completion or error details.
# Empty or "ok" when success is true; error detail when success is false.
string message
```

### triorb_static_interface/srv/GetWifiConfig.srv
```bash
#==[Service] Get Wi-Fi connection configuration==
# GUI API: GET /network/wifi/details               -> ROS 2 service /network/wifi/details/get (ssid = "")
#          GET /network/wifi/known-networks/{ssid} -> ROS 2 service /network/wifi/details/get (ssid set)
# Backend: triorb-system-cored NetworkService.GetWifiConfig
string ssid        # "" = currently connected network, otherwise the saved (known) network
---
WifiConfig config  # Wi-Fi configuration (password is always empty)
bool success       # false if the network is unknown or could not be read
uint8 code         # triorb_common_interface/ErrorCode constant (OK when success is true)
string message     # error detail when success is false; may contain a short note on success
```

# triorb_collaboration_interface 
## triorb_collaboration_interface/msg

### triorb_collaboration_interface/msg/ParentBind.msg
```bash
# ==[協調搬送] 仮想（荷物など）原点に対するロボットの相対姿勢==
std_msgs/Header header      # Header
string parent               # Parent name
string you                  # Your name or ip
float32 x                   # Relative position of the parent from you [m]
float32 y                   # Relative position of the parent from you [m]
float32 deg                 # Relative position of the parent from you [deg]
```

### triorb_collaboration_interface/msg/GroupCreate.msg
```bash
# ==[協調搬送] グループ構築情報==
std_msgs/Header header                              # Header
string master                                       # Master
triorb_collaboration_interface/ParentBind[] robots  # Robot informations
```

# triorb_sick_safety_plc_interface
## triorb_sick_safety_plc_interface/msg

### triorb_sick_safety_plc_interface/msg/BasicDataToPLC.msg
```bash
#==SICK Safety PLCへ送信する基本データ==
std_msgs/Header header              # timestamp
uint8 index                         # Assembly index of the byte array
bool watchdog_request_from_jetson   # JetsonからPLCへのウォッチドッグ要求
bool watchdog_response_to_plc       # PLCへのウォッチドッグ応答
bool emergency_stop_to_plc          # PLCへの非常停止要求(B接点)
bool deactivate_request_to_plc      # PLCへの管理停止要求(A接点)
bool sls_off_request_to_plc         # PLCへのSLS監視停止要求(A接点)
bool error_reset_request_to_plc     # PLCへのエラーリセット要求(A接点)
```

### triorb_sick_safety_plc_interface/msg/BasicDataFromPLC.msg
```bash
#==SICK Safety PLCから受信した基本データ==
std_msgs/Header header              # timestamp
uint8 index                         # Assembly index of the byte array
bool watchdog_request_from_plc      # PLCからのウォッチドッグ要求
bool watchdog_response_from_plc     # PLCからのウォッチドッグ応答
bool emergency_stop_from_plc        # PLCが非常停止中(B接点)
bool power_cut_from_plc             # PLCが動力遮断中(B接点)
bool unknown_error_from_plc         # PLCからの不明なエラー(A接点)
bool permit_auto_move_from_plc      # PLCからの自動移動許可信号(B接点)
bool permit_manual_move_from_plc    # PLCからの自動移動許可信号(B接点)
bool sls_off_from_plc               # PLCからのSLS監視停止状態信号(A接点)
```

# triorb_navigation_interface
## triorb_navigation_interface/msg

### triorb_navigation_interface/msg/NavigationPose.msg
```bash
std_msgs/Header header   # この姿勢の時刻と frame_i

# TF source used for localization
uint32 TF_SOURCE_UNSPECIFIED=0
uint32 TF_SOURCE_VSLAM=1
uint32 TF_SOURCE_TAGSLAM=2
uint32 TF_SOURCE_COLLAB=3
uint32 source

float64 x
float64 y
float64 deg
bool valid #現在姿勢が取れているか

uint8 CONFIDENCE_LOW=0
uint8 CONFIDENCE_MIDDLE=1
uint8 CONFIDENCE_HIGH =2
uint8 confidence
```

### triorb_navigation_interface/msg/NavigationResult.msg
```bash
uint16 TIMEOUT_FAILED=0
uint16 HALF_TIMEOUT=1
uint16 TRANSFORM_FAILED=2
uint16 NO_CHANGE_TIMESTAMP=3
uint16 FORCE_STOP=4
uint16 NAVIGATION_FAILED=5
uint16 NAVIGATION_SUCCESS=6
uint16 PROGRESS=7
uint16 FORCE_SUCCESS=8
uint16 LOST_FAILED=9
uint16 BLOCKED_BY_PERMIT=10
uint16 REJECT=255
uint16 NONE=65535
uint16 result
```

### triorb_navigation_interface/msg/NavigationState.msg
```bash
std_msgs/Header header
triorb_drive_interface/TriorbSetPos3 target
NavigationPose current_pose
uint8 STAND_BY=0
uint8 NAVIGATE=1
uint8 PAUSE=2
uint8 SUCCESS=3
uint8 FAILED=4
uint8 LEAVE_GOAL=5
uint8 navigate_state
float32 elapsed_sec
NavigationResult navigation_result
```

## triorb_navigation_interface/action

### triorb_navigation_interface/action/ExecuteTriorbSetPos3.action
```bash
triorb_drive_interface/TriorbSetPos3 target
---
NavigationState state
---
NavigationState state
```

# triorb_task_orchestrator_interface
## triorb_task_orchestrator_interface/msg

### triorb_task_orchestrator_interface/msg/Event.msg
```bash
builtin_interfaces/Time stamp
string source
string message
```

### triorb_task_orchestrator_interface/msg/Result.msg
```bash
builtin_interfaces/Time stamp
string source
string message
```

### triorb_task_orchestrator_interface/msg/RouteFileInfo.msg
```bash
string file_name
builtin_interfaces/Time created_at
builtin_interfaces/Time updated_at
uint64 size_bytes
```

### triorb_task_orchestrator_interface/msg/RouteSequenceItem.msg
```bash
string type
string name
string value
```

### triorb_task_orchestrator_interface/msg/TaskExecutionState.msg
```bash
string current_state
uint32 loop
uint32 loop_index
uint32 current_sequence_index
uint32 total_sequences
string source_file
string current_sequence_name
string current_path
uint32 current_depth
```

## triorb_task_orchestrator_interface/srv

### triorb_task_orchestrator_interface/srv/DeleteTaskFile.srv
```bash
string file_name
---
bool deleted
string file_name
string message
```

### triorb_task_orchestrator_interface/srv/DownloadTaskFile.srv
```bash
string file_name
---
bool success
string file_name
uint8[] data
string message
```

### triorb_task_orchestrator_interface/srv/GetCurrentTask.srv
```bash
---
bool success
bool has_task
string message
string source_file
RouteSequenceItem[] sequence
float32 ratio_speed
float32 bias_accuracy_xy
float32 bias_accuracy_deg
uint32 loop
```

### triorb_task_orchestrator_interface/srv/GetEvents.srv
```bash
uint32 limit
---
bool success
string message
Event[] events
```

### triorb_task_orchestrator_interface/srv/GetResults.srv
```bash
uint32 limit
---
bool success
string message
Result[] results
```

### triorb_task_orchestrator_interface/srv/GetRoute.srv
```bash
string file_name
---
bool success
string message
string source_file
RouteSequenceItem[] sequence
```

### triorb_task_orchestrator_interface/srv/ListTasks.srv
```bash
---
bool success
string message
RouteFileInfo[] routefiles
```

### triorb_task_orchestrator_interface/srv/SaveRoute.srv
```bash
string source_file
RouteSequenceItem[] sequence
---
bool success
string message
RouteFileInfo routefile
```

### triorb_task_orchestrator_interface/srv/SetTaskExecutionCommand.srv
```bash
uint8 COMMAND_PAUSE=1
uint8 COMMAND_TERMINATE=2
uint8 COMMAND_RESUME=3
uint8 command
---
bool success
string message
TaskExecutionState state
```

### triorb_task_orchestrator_interface/srv/UploadTaskFile.srv
```bash
string file_name
uint8[] data
---
bool success
string file_name
builtin_interfaces/Time created_at
builtin_interfaces/Time updated_at
uint64 size_bytes
string message
```

## triorb_task_orchestrator_interface/action

### triorb_task_orchestrator_interface/action/ExecuteRoute.action
```bash
RouteSequenceItem[] sequence
float32 ratio_speed
float32 bias_accuracy_xy
float32 bias_accuracy_deg
uint32 loop
---
bool success
---
TaskExecutionState state
```

### triorb_task_orchestrator_interface/action/ExecuteTaskFile.action
```bash
string file_name
float32 ratio_speed
float32 bias_accuracy_xy
float32 bias_accuracy_deg
uint32 loop
---
bool success
---
TaskExecutionState state
```

# triorb_common_interface 
## triorb_common_interface/msg 
### triorb_common_interface/msg/ErrorCode.msg
```bash
#==失敗の種類==
# Service の応答・Action の結果の `uint8 code` に入れる値。定数だけで項目は持たない。
# 名前と番号は gRPC の google/rpc/code.proto と同じ。
uint8 OK=0                    # 成功
uint8 CANCELLED=1             # 呼び出し元が取り消した
uint8 UNKNOWN=2               # 種類が分からない失敗
uint8 INVALID_ARGUMENT=3      # 要求の値が不正（状態によらない）
uint8 DEADLINE_EXCEEDED=4     # 時間内に終わらなかった
uint8 NOT_FOUND=5             # 対象が無い
uint8 ALREADY_EXISTS=6        # 作ろうとした対象が既にある
uint8 PERMISSION_DENIED=7     # 権限が無い
uint8 RESOURCE_EXHAUSTED=8    # 容量・数の上限に達した
uint8 FAILED_PRECONDITION=9   # 今の状態では実行できない
uint8 ABORTED=10              # 競合などで中断した
uint8 OUT_OF_RANGE=11         # 値が有効な範囲の外
uint8 UNIMPLEMENTED=12        # 未対応・未実装
uint8 INTERNAL=13             # 内部の異常
uint8 UNAVAILABLE=14          # 一時的に使えない（再試行で直りうる）
uint8 DATA_LOSS=15            # データが失われた・壊れた
uint8 UNAUTHENTICATED=16      # 認証されていない
```

## triorb_common_interface/srv 
### triorb_common_interface/srv/SetBool.srv
```bash
#==汎用：真偽値の設定（std_srvs/srv/SetBool の代わり）==
bool data       # 設定する値
---
bool success    # 成功したか
uint8 code      # 失敗の種類。triorb_common_interface/ErrorCode の定数（成功は OK）
string message  # 結果・失敗の理由
```

### triorb_common_interface/srv/SetString.srv
```bash
#==汎用：文字列 1 つを渡す実行（triorb_static_interface/srv/SetScalarString の代わり）==
string request  # 渡す文字列
---
bool success    # 成功したか
uint8 code      # 失敗の種類。triorb_common_interface/ErrorCode の定数（成功は OK）
string message  # 結果・失敗の理由
```

### triorb_common_interface/srv/Trigger.srv
```bash
#==汎用：引数なしの実行（std_srvs/srv/Trigger の代わり）==
---
bool success    # 成功したか
uint8 code      # 失敗の種類。triorb_common_interface/ErrorCode の定数（成功は OK）
string message  # 結果・失敗の理由
```
