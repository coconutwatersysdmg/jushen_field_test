-- ============================================================
-- 现场装车数据库 建表脚本（对齐 DB200，待确认版）
-- 对应设计文档：docs/数据库表设计_DB200对齐版_待确认.md
--
-- 使用说明：
--   1. 在 Navicat 里先双击选中目标数据库，再执行本脚本
--      （本脚本不含 CREATE DATABASE / USE，避免选错库）
--   2. 主键 INT 自增，从 1 开始；其余字段一律 DEFAULT NULL
--   3. 不建任何外键，表之间只靠 run_id / pallet_id 逻辑对应
--   4. 备注里带"待确认"的字段，等甲方回复后再调整
--   5. 用 CREATE TABLE IF NOT EXISTS：重复执行不会报错、也不会删数据
-- ============================================================


-- 表 1：车次表（一辆车一条）
CREATE TABLE IF NOT EXISTS `vehicle_run` (
  `run_id`       INT AUTO_INCREMENT PRIMARY KEY COMMENT '记录编号，自增1,2,3',
  `vehicle_type` VARCHAR(50)  DEFAULT NULL COMMENT '车型：平板/高低板（待确认1：与DB200高低板标志的关系）',
  `plate_no`     VARCHAR(50)  DEFAULT NULL COMMENT '车牌号（待确认11：清单和DB200都没提，可删）',
  `start_time`   DATETIME     DEFAULT NULL COMMENT '开始时间',
  `end_time`     DATETIME     DEFAULT NULL COMMENT '结束时间',
  `status`       VARCHAR(20)  DEFAULT NULL COMMENT '状态：进行中/已完成/中止'
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci COMMENT='车次表：一辆车一条';


-- 表 2：底板测量表（一辆车一条，对应 DB200 雷达数据组）
CREATE TABLE IF NOT EXISTS `radar_measure` (
  `measure_id`         INT AUTO_INCREMENT PRIMARY KEY COMMENT '记录编号，自增',
  `run_id`             INT          DEFAULT NULL COMMENT '车次编号，逻辑对应 vehicle_run.run_id',
  `high_low_board_flag` TINYINT     DEFAULT NULL COMMENT '高低板车标志 Bool@150.1（待确认1：1是高低板还是平板）',
  `has_dunnage`        INT          DEFAULT NULL COMMENT '有无垫木 Int@152，1=有 2=无',
  `has_front_baffle`   INT          DEFAULT NULL COMMENT '有前挡板 Int@154，1=有 2=无',
  `length`             INT          DEFAULT NULL COMMENT '底板长 DInt@156（待确认2：单位）',
  `width`              INT          DEFAULT NULL COMMENT '底板宽 DInt@160（待确认2：单位）',
  `height`             INT          DEFAULT NULL COMMENT '底板高 DInt@164（待确认2：单位）',
  `deflection_angle`   INT          DEFAULT NULL COMMENT '偏转角度 DInt@168（待确认2：度和单位）',
  `front_board_length` INT          DEFAULT NULL COMMENT '前车板长 DInt@172（待确认3：要不要存）',
  `front_board_width`  INT          DEFAULT NULL COMMENT '前车板宽 DInt@176（待确认3）',
  `front_board_height` INT          DEFAULT NULL COMMENT '前车板高 DInt@180（待确认3）',
  `rear_board_length`  INT          DEFAULT NULL COMMENT '后车板长 DInt@184（待确认3）',
  `rear_board_width`   INT          DEFAULT NULL COMMENT '后车板宽 DInt@188（待确认3）',
  `rear_board_height`  INT          DEFAULT NULL COMMENT '后车板高 DInt@192（待确认3）',
  `corners_json`       VARCHAR(2000) DEFAULT NULL COMMENT '8个角点坐标，顺序X1,Y1,Z1...X8,Y8,Z8，对应DInt@196~288共24个数',
  `comp_axe1`          INT          DEFAULT NULL COMMENT '人工补偿AxE1 DInt@292，正数=更靠近车头（待确认4）',
  `comp_axe2`          INT          DEFAULT NULL COMMENT '人工补偿AxE2 DInt@296，正数=更靠近车头（待确认4）',
  `comp_ay`            INT          DEFAULT NULL COMMENT '人工补偿Ay DInt@300，正数=更靠近驾驶室（待确认4）',
  `point_cloud_path`   VARCHAR(500) DEFAULT NULL COMMENT '原始点云路径（待确认11：DB200无此字段，本地留底）',
  `scan_time`          DATETIME     DEFAULT NULL COMMENT '扫描时间',
  `measured_at`        DATETIME     DEFAULT NULL COMMENT '测量完成时间'
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci COMMENT='底板测量表：一辆车一条';


-- 表 3：海康角点表（一个角点一条，对应 DB200 视觉角点组）
CREATE TABLE IF NOT EXISTS `hik_photo` (
  `photo_id`   INT AUTO_INCREMENT PRIMARY KEY COMMENT '记录编号，自增',
  `run_id`     INT           DEFAULT NULL COMMENT '车次编号，逻辑对应 vehicle_run.run_id',
  `corner_no`  TINYINT       DEFAULT NULL COMMENT '角点编号1~8，Bool@102.0（待确认6：8个位还是一个编号）',
  `photo_path` VARCHAR(500)  DEFAULT NULL COMMENT '照片路径（待确认11：DB200无此字段，本地留底）',
  `capture_x`  DOUBLE        DEFAULT NULL COMMENT '拍照位坐标X Real@104（待确认5：发这组还是结果坐标）',
  `capture_y`  DOUBLE        DEFAULT NULL COMMENT '拍照位坐标Y Real@108',
  `capture_z`  DOUBLE        DEFAULT NULL COMMENT '拍照位坐标Z Real@112',
  `capture_r`  DOUBLE        DEFAULT NULL COMMENT '拍照位坐标R Real@116（待确认2：单位）',
  `result_x`   DOUBLE        DEFAULT NULL COMMENT '拍照结果坐标X Real@120（待确认5）',
  `result_y`   DOUBLE        DEFAULT NULL COMMENT '拍照结果坐标Y Real@124',
  `result_z`   DOUBLE        DEFAULT NULL COMMENT '拍照结果坐标Z Real@128',
  `result_r`   DOUBLE        DEFAULT NULL COMMENT '拍照结果坐标R Real@132',
  `captured_at` DATETIME     DEFAULT NULL COMMENT '拍照时间'
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci COMMENT='海康角点表：一个角点一条';


-- 表 4：托盘作业表（一个托盘一条，对应 DB200 视觉引导叉取组）
CREATE TABLE IF NOT EXISTS `pallet_task` (
  `pallet_id`        INT AUTO_INCREMENT PRIMARY KEY COMMENT '记录编号，自增',
  `run_id`           INT           DEFAULT NULL COMMENT '车次编号，逻辑对应 vehicle_run.run_id',
  `round_no`         INT           DEFAULT NULL COMMENT '本车第几托盘，从1开始',
  `pick_photo_path`  VARCHAR(500)  DEFAULT NULL COMMENT '插孔照片路径（待确认11：DB200无此字段）',
  `pick_capture_x`   DOUBLE        DEFAULT NULL COMMENT '拍插孔时拍照位坐标X Real@2，清单要求下传',
  `pick_capture_y`   DOUBLE        DEFAULT NULL COMMENT '拍照位坐标Y Real@6',
  `pick_capture_z`   DOUBLE        DEFAULT NULL COMMENT '拍照位坐标Z Real@10',
  `pick_capture_r`   DOUBLE        DEFAULT NULL COMMENT '拍照位坐标R Real@14（待确认2：单位）',
  `pick_result_x`    DOUBLE        DEFAULT NULL COMMENT '算法插取坐标X Real@18，清单要求下传',
  `pick_result_y`    DOUBLE        DEFAULT NULL COMMENT '插取坐标Y Real@22',
  `pick_result_z`    DOUBLE        DEFAULT NULL COMMENT '插取坐标Z Real@26',
  `pick_result_r`    DOUBLE        DEFAULT NULL COMMENT '插取坐标R Real@30',
  `place_capture_x`  DOUBLE        DEFAULT NULL COMMENT '放货后叉臂停稳拍照位X（待确认7：DB200四组里找不到对应字段）',
  `place_capture_y`  DOUBLE        DEFAULT NULL COMMENT '放货后拍照位Y（待确认7）',
  `place_capture_z`  DOUBLE        DEFAULT NULL COMMENT '放货后拍照位Z（待确认7）',
  `place_capture_r`  DOUBLE        DEFAULT NULL COMMENT '放货后拍照位R（待确认7）',
  `place_photo_path` VARCHAR(500)  DEFAULT NULL COMMENT '放货后照片路径（待确认11）',
  `pick_done`        TINYINT       DEFAULT NULL COMMENT '插取完成1/0（待确认11：DB200无对应字段）',
  `started_at`       DATETIME      DEFAULT NULL COMMENT '本托盘开始时间',
  `finished_at`      DATETIME      DEFAULT NULL COMMENT '本托盘结束时间'
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci COMMENT='托盘作业表：一个托盘一条';


-- 表 5：垂直度表（对应 DB200 视觉垂直度组，清单里没提）
CREATE TABLE IF NOT EXISTS `verticality_check` (
  `check_id`         INT AUTO_INCREMENT PRIMARY KEY COMMENT '记录编号，自增',
  `run_id`           INT       DEFAULT NULL COMMENT '车次编号，逻辑对应 vehicle_run.run_id',
  `pallet_id`        INT       DEFAULT NULL COMMENT '托盘编号（待确认8：这组是车级还是托盘级）',
  `center_deflect_0` INT       DEFAULT NULL COMMENT '中心点偏转0：上下两拖丝包前后偏差mm DInt@52，上层右超出下层为正',
  `center_deflect_1` INT       DEFAULT NULL COMMENT '中心点偏转1：上下两拖丝包左右偏差mm DInt@56，上层比下层远离相机为正',
  `captured_at`      DATETIME  DEFAULT NULL COMMENT '检测时间（待确认11：是不是步骤10的偏差）'
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci COMMENT='垂直度表：对应DB200视觉垂直度组';


-- 表 6：下传记录表（每次给东华方传数据一条）
CREATE TABLE IF NOT EXISTS `transfer_log` (
  `transfer_id`  INT AUTO_INCREMENT PRIMARY KEY COMMENT '记录编号，自增',
  `run_id`       INT           DEFAULT NULL COMMENT '车次编号，逻辑对应 vehicle_run.run_id',
  `pallet_id`    INT           DEFAULT NULL COMMENT '托盘编号；车级数据为空',
  `group_code`   VARCHAR(30)   DEFAULT NULL COMMENT '数据组：RADAR/VISION_CORNER/VISION_FORK/VERTICALITY',
  `payload_json` VARCHAR(4000) DEFAULT NULL COMMENT '当时写进DB200 send区的值快照（待确认9：DB200是变量不是报文）',
  `sent_at`      DATETIME      DEFAULT NULL COMMENT '发出时间，置开始处理标志的时刻',
  `ack_received` TINYINT       DEFAULT NULL COMMENT '收到接收数据了吗1/0，对应rev区处理完毕标志；流程只认这个',
  `parse_status` VARCHAR(20)   DEFAULT NULL COMMENT '解析结果：只记录不挡流程（待确认10：DB200无此字段）'
) ENGINE=InnoDB DEFAULT CHARSET=utf8mb4 COLLATE=utf8mb4_unicode_ci COMMENT='下传记录表：每次下传一条';
