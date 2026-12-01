## 2026-11-30：物料对齐实用场景复查（二次）

- 静止物料相机切换模式、snapshot、灰度图分配和跟踪更新异常均在诊断任务中报错退回IDLE，仍可处理STATUS/CANCEL；保留正式比赛任务异常策略和原识别/跟踪关联门限，不通过扩大同色关联距离规避身份错误。
- 视觉动作9的STARTED应答追加session及started_ms：#BTLOG,PID_TEST,id,STARTED,state,reason,9,session,started_ms。原7字段顺序保留，普通43列和视觉20字段不变；沿用既有应答保留/重试队列，不在UART回调中增加控制或计算。网页按匹配请求的STARTED绑定本轮视觉会话和时间窗口，拒绝旧会话、启动前时间、倒退时间/步号和终态后RUNNING。MCU单独重启session回到1及uint32时间回绕可用。旧7字段固件保留原兼容行为，只有更新固件才具备明确会话绑定。
- 取消/超时后的视觉启动链在BLE写队列真正开始发送前重新确认请求仍有效；未发送的旧RUN/配置命令作废。已经开始发送的一行仍完整发送，避免截断UART文本污染下一条STOP；已发送RUN须等待STOP/车辆终态，不能把网页取消视为物理停车。
- 观察/跟踪到用户时限时，无观测、最后观测失效或丢失报VISION故障；仍在微调则TIMEOUT；只有有近期有效观测且未处于微调中的观察/跟踪任务才正常结束。已收到ARRIVED/IDLE确认的单次成功优先于用户时限判断。网页遥测超过1.5s没有新帧时明确显示车辆状态未知并持续刷新年龄。
- 实车局限：BT10透明串口未提供无线断连通知/远程命令心跳停车机制，电脑断开不保证车辆立即停车；仍受既有单步/总时限保护。原跟踪身份门可在大画面跳变后退出，保持保护不冒险改认同色新目标；先以较小微调步长实测。多个同色物料、顶面遮挡/过小、灯光阈值、镜头高度/俯仰改变、J矩阵符号不对均需实测处理。当前对齐图像中心，不代表夹爪夹取点。OpenMV原生取帧/识别若永久卡死，Python异常捕获不能解救原生挂起；STM32独立有界退出。
- 未新增/删除/改名源码、目录或工程输入；本轮不改比赛动作、PID默认值、引脚、UART/TIM6分配，不烧录、不发车。

- 验证PASS：完整tests/race（实际OpenMV主循环相机模式切换/取帧/灰度分配异常后STATUS恢复及既有协议/身份用例）、tests/ulog（包括实际运行时STARTED会话/时间格式，末态丢失/过期/运动中到期分类）、完整node viewer/test.cjs（会话绑定、旧终态、时间/步号倒退、MCU复位/回绕、取消排队RUN、遥测中断显示），JS语法/独立v3/v4构建、OpenMV语法、git diff --check。Keil PID_Test/GongChuangSai均0错误、2条既有日志变量未使用警告并生成HEX；未烧录。中间网页用例曾因DOM桩缺clearTimeout而FAIL，补齐桩后完整重跑PASS；扩大跟踪关联门的实验用例断言FAIL，已撤回实验并保留原关联门，最终完整回归PASS。NOT_RUN：真实蓝牙延迟/丢链、相机原生耗时与异常、安装标定、底盘方向/停稳/对齐收敛及浏览器真实布局。


- 同步SYNC FAIL：已核对开发分支和origin，标准脚本以本轮16文件清单执行，因清单外22个既存混改文件拒绝；未暂存、未创建新提交、未推送。当前HEAD dfbcc02，远程开发分支只读核验为7b075ce0291d53d9600690b9b442d26b868dab55；本轮修复仅在本地。


## 2026-11-30：静止物料对齐识别/驱动时序复查

- 修复静止物料POS使用Kalman运动预测/滤波中心的问题：仅此诊断模式改用本帧顶面实测中心；比赛物料跟踪滤波输出不变。Track新增实测中心与独立连续命中计数，漏检后重新累计3帧，保留原hits语义和身份锁定。
- 修复旧版ARRIVED,MATERIAL,0,dx,dy可干扰活动中的圆环/物料对齐会话；活动会话拒绝该旧报文。静止物料检测异常（含内存分配异常）发送MATERIAL_DETECT_FAILED并回到相机IDLE，后续STATUS/CANCEL仍可处理。
- 时序核对：主循环Vision_Poll先于AppPidTest_Poll；相机CFG准备等待真实IDLE（2s），RUN接受不等于相机已经接受；ACK,ALIGN_MATERIAL后才进入WAIT_POS；匹配类型/目标/session/step的POS才可驱动。有限步到位且低速连续180ms后STEP_DONE，随后只使用新画面。单次对齐需4次容差内观测及ACK,ARRIVED/IDLE确认。
- 超时仍有界：启动ACK1.6s、首次识别10s、后续识别及收尾2.5s、总35s（另有用户时限及单步运动看门狗）。通讯丢帧不做无界等待；丢STEP_DONE/POS会报错停车，不能声称自动无损恢复。OpenMV一次snapshot/检测耗时仍需实测，主机不能证明真实帧率或硬件无阻塞。
- PASS：race完整GCC回归（含真实MaterialTracker漏检重确认/原始中心、真实OpenMV异常后STATUS恢复、旧ARRIVED隔离）、ULog/PID_Test完整主机回归；Keil PID_Test和GongChuangSai增量编译均0错误0警告、已生成HEX；git diff --check。网页本轮未修改。NOT_RUN：烧录、OpenMV实机执行/耗时、颜色阈值、J矩阵标定、方向/停稳/连续对齐及蓝牙实测。需同时更新STM32 PID_Test和OpenMV main.py/utils.py才具备本轮修复。

- 同步 SYNC FAIL：标准脚本按本轮8个文件显式清单执行，因清单外30个既存未提交修改拒绝；未暂存、未新增提交、未推送。当前HEAD dfbcc02。远程只读查询确认开发分支SHA为7b075ce0291d53d9600690b9b442d26b868dab55（首次查询端口权限拒绝，提权查询成功）；远程未包含本轮成果。


## 2026-11-30：静止彩色物料定位与跟踪测试

- 按用户要求在原视觉测试卡片增加“测试对象→静止彩色物料”，支持只观察、单次对齐后停车、持续保持同一物块对齐；颜色沿用 OpenMV：1红、2黄、3蓝、4绿、5黑、6浅蓝。目标须先在视野内，固定物块/镜头高度姿态；本测试只平移底盘，不搜索全场、不执行夹取或转盘动作。
- 复用 AppRingAlign、唯一底盘位置/速度环和 PID_Test 动作9，不增加第二套FSM/PID/UART回调；动作10夹取及正式比赛入口保持原样。BT10新增 MATCAL/MATCFG，沿用 RING_CALIBRATED/RING_CONFIGURED 成功应答和 RESET→CAL(运动时)→CFG(相机真实空闲)→RUN9；不要求 PID_ARMED/停车补传。
- OpenMV新增显式 ALIGN_MATERIAL,color,session 命令，复用 V4 包装和 STEP_DONE/ARRIVED/ACK/IDLE；POS/LOST 带 MATERIAL_STATIC 类型，POS带session/step，物料LOST也校验session/step。圆环报文保持原格式。不同类型、会话或步号的观测不能驱动车辆。
- 静止测试仅显式绕过转盘径向门，继续使用原 color_blobs/material_candidates 顶面圆检测/MaterialTracker；普通 JOB11～16 的转盘门、JOB40/41/42及任务进度保留。先过滤所选颜色再进入三目标容量的跟踪器；候选连续命中至少3次，锁定同一track ID。同色多候选或目标身份变化报错退出，丢失后等待原有有界超时。摄像头随车移动时不以图像速度S状态判断世界物块静止。
- 观察及微调沿用“新观测→有限步→真实停稳180ms→STEP_DONE→新观测”；首次10s/后续2.5s/ACK1.6s/总35s及用户时限继续生效，成功需4次稳定新观测和确认收尾。当前步期间丢失只允许完成该有限步，不以旧坐标继续修正。
- 圆环/物料J矩阵分别保存在浏览器本地；切换对象清空三点与曲线，运行中禁止切换。固件切换对象会使原J失效，CAL切换也撤销旧相机准备许可；相同对象停车后CAL仍兼容原CFG→CAL用法。观察无需J，运动须当前对象实测J和非零X/Y外环，不改PID默认值。
- 普通ULog43数值列不变；10Hz视觉元数据用 #BTLOG,MATERIAL_STATIC,... 区分，网页显示目标中心、dx/dy曲线、阶段、有效性、会话、步号和诊断，可单独下载带subject列的观测CSV。网页自测明确标为模拟，不发蓝牙指令，也不能作为实测标定。
- PASS：GCC race/UART/ring及完整ULog/PID_Test回归、实际OpenMV主循环/协议解码器/顶面检测函数（摄像头/串口桩）、完整node viewer/test.cjs、网页构建、JS语法和git diff --check。覆盖六色范围、其它颜色不挤占跟踪器、类型/会话/步号隔离、原转盘门保留、同色歧义/身份变化、标定隔离、无Burst运行/观察零PWM、停止/复测及模拟不发车。新增相机准备失效逻辑曾使原CFG→CAL回归FAIL；改为仅配置或对象切换撤销许可，修复后全套PASS。Keil PID_Test和GongChuangSai依次全量构建，均0 Error(s)/2既有Warning(s)，HEX已生成；UV4进程码1表示有警告。物理摄像头颜色阈值/顶面检测率、跟踪ID稳定性、蓝牙/USART3真实延迟、安装高度/标定/方向/步长/收敛及连续实车测试均NOT_RUN，未烧录或发车。
- 同步 SYNC FAIL：已核对origin为Wangdachang888/GongChuangSai，在授权开发分支调用标准tools/commit_and_push.ps1显式26文件清单；因清单外12个既存混改文件被脚本拒绝，未暂存、未创建本轮提交或推送，保留本地成果。没有绕过脚本或扩大提交范围。远程只读查询在沙箱端口拒绝后提权成功，开发分支SHA为7b075ce0291d53d9600690b9b442d26b868dab55；该SHA不代表本轮本地代码已经同步。

## 2026-11-30：PID_Test 指定托盘夹取与归位

- 用户授权在 PID_Test 中测试夹取；新增动作 10，复用 PickFsm/现有升降及舵机驱动，不新建源码或控制器。正式 AppRace 不调用指定盘接口，保持原流程。
- 固定盘号：默认姿态 1 朝车头、2 朝内、3 朝车尾；PC7 180°安装成默认 T 形。俯视增角顺时针时装卸角为 270°/180°/90°，逆时针交换1/3；绝对定位，不跨0/359°边界。理论角度及等半径/轴心/夹爪中心关系需实测。
- 正反向均在任何升降夹取动作前，先定位指定盘并等待PC7不忙。正向松爪软件轨迹结束后再等待500ms，按用户指定的“超过400ms即可允许归位”条件，托盘回180°，同时机构回转，保留原下降交错；等待托盘及机构均完成才报告成功。500ms为用户指定的时序假设，非传感器放稳证明。
- 反向复用同一盘号/角度，175→141mm夹紧，再升175mm并向外转，完成后发托盘回180°命令；下降24mm放料、回人工零位，等托盘完成。每次只处理一块，不增加完整比赛自动取放链。
- BT10主循环解析 @PID PICKCFG <id> <slot1..3> <reverse0/1> <clockwise0/1>，配置不驱动机构；@PID TEST <id> 10沿用预热/IMU/真实停车/日志安全门，使用普通ULog43，不要求PID Burst。新增PICK状态元数据；夹取时四轮零PWM且继续测速。取消/故障停升降并关闭舵机输出，不自动复位机构；每次须重新配置、人工确认零位。
- 网页新增独立夹取卡片，串行等待RESET/配置/STARTED，支持任意盘正反向、实际转向选择和每轮人工零位确认；停止取消启动链，迟到配置应答不能启动。上电不自动运动，PC7正常动作后回180°；不是自动寻零。
- PASS：tests/ulog/run.ps1、tests/race/run.ps1、node viewer/build.cjs、完整node viewer/test.cjs、JS语法、git diff --check。覆盖12种盘号/方向/正反向组合、慢托盘阻挡升降、松爪完成后500ms、归位等待、零底盘目标/PWM、真实命令解析/运行期故障/停止、网页串行启动与迟到ACK。
- Keil PID_Test及GongChuangSai全量编译均0 Error(s)/2既有Warning(s)，生成PID_Test.hex；UV4进程码1为警告。安装、实物旋向、开环零位、带载放稳/干涉/逆向取料、BT10及浏览器实际布局为NOT_RUN；未烧录。
- 同步SYNC FAIL：标准脚本因清单外17个既存混改文件拒绝暂存/提交，本轮没有新提交或推送，未绕过保护或扩大范围。当前HEAD仍dfbcc02。origin已核对为Wangdachang888/GongChuangSai；普通SSH查询受沙箱拒绝，按规则提权只读查询成功，远程开发分支SHA为7b075ce0291d53d9600690b9b442d26b868dab55，此值不代表本地修改已同步。

## 2026-11-29：圆环网页三点标定与局部微调预览

- 根据用户“未标定”反馈，补齐首次使用流程；三点 A→B(X)、B→C(Y)，实测有符号厘米位移换算 px/m，支持实时只观察取圆心/手填，不再要求用户手算矩阵。
- 拒绝空值、超范围、图像变化不足、近奇异、过期/模拟/错编号取点；不覆盖旧有效矩阵。预览复用固件负逆矩阵、0.35 增益和毫米限幅，以车体前后/左右显示预计修正，不宣称实际方向已验收。
- 仅改现有网页、测试和文档，不改固件/比赛/PID；计算器不发送蓝牙命令，下一轮开始仍沿原 RINGCAL 安全门写入。
- PASS：网页构建、全套 node viewer/test.cjs、JS 语法、git diff --check；首次测试断言误用曾 FAIL，修正后全套重跑通过。实车标定/方向/精度及浏览器实际布局 NOT_RUN，未改固件因此未重编译；同步结果见项目状态。

## 2026-11-30：圆环识别/驱动闭环时序修复

- OpenMV STEP_DONE 后只允许接收请求之后的新测量，修复隔帧检测复用旧坐标；真实命令循环回归先 FAIL、补丁后 PASS。完整校验的 CANCEL 可重建序号边界，解决仅复位 STM32 后相机拒收低序号命令，其他请求保持序号去重。
- 匹配目标的 LOST 同时失效化 VisionPosition 和 AppRingAlign 的观测副本，清稳定计数；POS 后紧接 LOST 不得再下发修正。活动圆环串口故障在主循环立即走停车路径。
- 完成必须收到同一 session 的 ACK,ARRIVED → IDLE；收尾超时 2.5 s，首次数字确认最多 10 s，后续 2.5 s，总时限不变。观察/跟踪截止前从未有效识别时报告故障，不显示正常完成。
- 网页显示真实阶段，运动时标注历史观测，未识别前不画假圆心；43 列及原 V4 字段、默认 PID、TIM6、UART 分配和比赛路线不变。
- PASS：GCC race/ulog、实际 OpenMV 循环与序号解码器（设备桩）、网页构建/语法/完整回归、差异检查；Keil 两 Target 均 0 errors / 2 既有 warnings，重新生成 HEX。真实摄像头和车辆验收 NOT_RUN；需要配套更新固件、OpenMV main.py/utils.py 与网页。标准脚本因既存清单外混改拒绝提交，SYNC FAIL；远程 SHA 已查询（见 PROJECT_STATE），本轮修复未推送。

## 2026-11-28：圆环启动前真实相机握手与串口恢复

- 根因复查：TEST_RESET 仅复位测试/日志，不会终止 OpenMV 遗留任务；Vision.ready 只代表 RX 接收开启，之前仍会直接发送 ALIGN。串口发送失败的 tx_fault 持久锁存、ORE 后未重新接收，会导致蓝牙正常但视觉链无法继续。
- RINGCFG 配置后先向 OpenMV 发送 CANCEL，非阻塞等待真实 IDLE/ACK,IDLE，确认后才回复 RING_CONFIGURED；2 秒无确认报 RING_CAMERA_TIMEOUT，相机 ERR 报 RING_CAMERA_ERROR。未完成准备、已停止/复位或准备超时都不允许 RUN9；停止取消待准备，迟到空闲帧不能单独授权运动。
- 停车配置阶段调用现有 Vision 模块恢复 USART3 的故障：终止 IT 收发、清 ORE、释放旧 TX 队列、重新开启 RX，然后重新握手。此恢复仅编译进 PID_Test，不在 ISR、比赛或运动中自动重启串口，不修改波特率/引脚/时序/PID/标定门。
- 网页新增相机诊断行：本次配置结果、RX 状态、协议状态、有效帧/错误帧计数及 RX/TX 故障；启动拒绝明确区分 18 秒预热、IMU、停车、日志与相机准备，配置失败不发送运动命令。43 列数值格式不变。
- 测试覆盖真实 UART 队列/回调下 TX 故障恢复和 RX 重启、相机无应答超时、协议 ERR、停止准备与迟到确认、连续下一轮；另执行实际 OpenMV main.py 的命令循环（摄像头/识别桩），覆盖 ALIGN/CANCEL/空闲ACK/再启/STEP_DONE/ARRIVED。
- 验证 PASS：GCC 比赛/UART/圆环与完整 ULog/PID_Test 回归、真实 OpenMV 命令循环（识别桩）、完整网页回归、网页构建、git diff --check。Keil PID_Test 和 GongChuangSai 全量编译均 0 errors / 2 既有 warnings，已生成测试 HEX。测试中曾将诊断行与应答行重复计数导致 FAIL，修正测试匹配后重跑 PASS。硬件、图像识别、标定、运动方向和连续实车验收 NOT_RUN；未自动烧录或发车。
- 同步 SYNC FAIL：标准脚本仍因五个既存混改文件拒绝创建提交，未推送；HEAD 仍 dfbcc02。origin 正确，远程 SHA 查询因 github.com DNS 失败未确认。所有修复保留本地。

## 2026-11-28：圆环测试异常退出与启动竞态复查

- 修复 V4 圆环期间仍接受旧 7 字段 POS 的协议串扰；严格使用目标/session/step 关联的 9 字段观测。
- 相机在未完成对齐时返回 IDLE，立即标记 RING_UNEXPECTED_IDLE 并停车，不再保留伪运行状态。第四次稳定观测的 ARRIVED 发送失败立即向调用层报告失败并恢复限速。
- 取消圆环后等待真实空闲确认；WAIT_IDLE 且圆环 ERROR 时每秒非阻塞重发 CANCEL，收到 IDLE/ACK,IDLE 后停止重试。没有相机响应仍禁止运动，不伪造已就绪。
- 网页启动期间拒绝其他测试 STATUS/RESET、低速设置、参数读写和高频 ARM，避免请求编号被覆盖；停止仍可用。旧观测定时刷新不覆盖启动进度。
- 检查排除了“正常微调超过450ms必然被旧观测超时打断”的初始猜测：MarkMoving 已清除 pos.valid；未修改该超时保护或 PID/比赛动作。
- 验证及同步结果见本次会话最终回复；实车烧录、断线/相机重启、方向和连续多轮验收 NOT_RUN。
- 本轮实际验证 PASS：tests/race/run.ps1、tests/ulog/run.ps1、node viewer/build.cjs、node viewer/test.cjs、git diff --check；Keil 两 Target 全量重建均 0 errors / 2 既有 warnings。网页新增互斥测试首次因断言在 BLE 分片发送完成前抓取计数而 FAIL，修正测试同步点后完整重跑 PASS。
- 同步：标准脚本因五个此前混改文件拒绝提交，未创建本轮提交（HEAD 仍 dfbcc02）；普通远程查询 github.com DNS 失败，远程 SHA 未确认。保留全部本地修改，未擅自打包无关内容。

## 2026-11-28：新增数字圆环网页观察、单次对齐与持续跟踪

- 新增 PID_Test 动作 9 和 RINGCFG/RINGCAL 行命令；沿用 AppRingAlign/Vision V4/既有 UART 回调和唯一底盘位置环。比赛默认单次模式，未新增正式源码文件或硬件资源。
- 网页提供数字编号选择、限速/步长/容差/时长、RAM 标定、圆心图、带纵轴的误差曲线、观测 CSV 和不发车模拟自测。开始逐条等 ACK，停止/断线中断启动链，迟到回复不再触发运动；普通 43 列日志按原仓库分轮保存。
- 零矩阵不得驱动；观察模式零 PWM 但保留测速。毫米微调临时收紧测试容差，所有停止出口恢复容差/限速；单次合格计数在新微调时清零，持续跟踪不提前发送 ARRIVED，累计微调次数独立于收敛保护计数。
- 修复空闲 OpenMV 的 ACK,IDLE 取消应答，以及故障/取消后圆环重复启动的第二套停车计时问题；只复用 RESET 已验证的真实停车条件，不放宽原 PID 参数写入门控。
- 回归实现过程中曾出现 FAIL，修复后 GCC 比赛/日志/PID_Test、网页全套、生成页一致性与差异检查 PASS。Keil 两 Target 全量编译均 0 errors / 2 existing warnings；已生成测试 HEX。比赛 Map 不含 AppPidTest。实机及浏览器实际布局验收 NOT_RUN。
- 硬件验收项目已补充；未烧录、未自动驱动车辆。标准脚本因五个此前混改文件拒绝提交（SYNC FAIL），没有新增提交或推送；远程 SHA 两次查询均因 github.com DNS 解析失败未确认。

## 2026-11-28：修复位置外环路线测试完整链路

- 修复动作 8 运行期被高频采集检查误停、ROUTECFG 未选择路线动作及残留 Burst 抑制普通 43 列日志的问题。
- 修复上轮速度测试残留 body_frame、非零航向下目标方向错误、低速/斜向限速及日志目标/实测速度坐标不一致；测试停止恢复原速度上限。比赛位置环控制差异均由 PID_Test 编译条件隔离。
- 网页按 STARTED 分开曲线和归档，每轮 END 均生成下载；终态区分到位、超时、取消和故障，缺帧时提示补读状态。补齐停止/状态回复的终态确认，不把日志结束当作路线成功。
- 更新操作顺序、手动外环文案和架构说明，保留单一位置环、43列协议和原硬件调度。
- 主机回归曾因 HAL/DOM 桩缺失 FAIL，修复桩后完整网页回归（含 STOP/状态补读、多轮归档/下载）PASS；ULog/比赛 GCC 回归、HTML 构建/一致性和差异检查 PASS。Keil 两 Target 均 0 errors / 2 existing warnings，PID_Test HEX 已生成。烧录、BT10 和机械验收 NOT_RUN。
- 标准提交推送脚本因既有混合工作区修改拒绝；未新增提交/推送。远程 SHA 查询因 DNS 失败未完成，不宣称已同步。

## 2026-11-22：扩展在线死区补偿范围至 800

- 固件 `@PID CONFIG`、网页单轮/四轮配置和校验提示统一支持死区补偿 `0…800`。
- 开环扫描动作不变，仍直接输出 `±20…±1000`，不会叠加当前死区补偿。
# AI 维护变更日志

## 2026-11-23：低速测试增加自转与死区范围扩展

- PID_Test 动作 6 增加原地左转/右转，方向编号 4/5；方向 0…3 的前后/左右测试保持兼容。
- 在线死区补偿输入和固件校验上限扩展到 `1000`。
- 主机回归通过；自转方向、最大死区和实车机械安全仍为 `NOT_RUN`。

## 2026-11-22：修复 AB 四边沿 T 法低速测速归零

- 四路编码器 A/B 两相均启用 EXTI 上升沿和下降沿时间戳，保留 TIM2/TIM3/TIM4/TIM5 的 TI12 硬件计数；每个 AB 边沿按 1 个有效计数换算，避免 CH1 单边沿在 6 mm/s 时约 380 ms 间隔而触发超时。
- T 法无边沿超时从 120 ms 调整为 180 ms，覆盖约 6 mm/s 与 12 mm/s；超时直接清除速度 LPF，避免停车后残留旧速度。
- 未修改 PID、前馈、死区、Kick、PWM、运动学或比赛状态机。主机合成测试 PASS；烧录和四轮实车 6/12 mm/s 验证 NOT_RUN。



## 2026-11-22：修复 live-only PID_Test 的第二轮网页门控

- 正式关闭停车自动上传时，固件终态发送普通 `#BTLOG,END`；网页现在把它和兼容的 `#BTLOG,PID_END` 都识别为实时流结束。
- 将“实时流已结束”与“停车缓存上传完整”分开记录，避免没有 `PID_STATS` 时把第二轮测试永久拦截；RESET 的 `READY` 回复也会释放残留网页门控。
- 增加 live-only `#BTLOG,END` 回归，重新生成 v3/v4 独立网页。比赛流程和固件控制未修改。
- 验证：`node viewer/build.cjs`、`node viewer/test.cjs`、`tests/ulog/run.ps1`、`tests/race/run.ps1`、`git diff --check` PASS；Keil、烧录和 BT10 实车连续轮次仍为 NOT_RUN。

## 2026-11-22：修复 PID_Test 连续轮次卡在 RESET/START 握手

- `TEST_RESET` 增加独立停车安全观察；在 PID_Test 终态、取消、超时或故障后清理残留 Burst，并调用 `ULog_Rearm()` 重新打开已结束的实时日志会话。
- UART2 发送遇到 `HAL_BUSY` 时保留未完成队列，不推进 `tail`，后续主循环重试；普通 `@PID START` 失败排队发送明确的 `PID_REJECTED` 原因。
- 网页在发送前登记 PID 请求，严格按请求 ID接收回复；防止重复启动，超时/取消/迟到 ARM 会清理普通采集，`PID_END` 清除旧的待启动状态。
- 新增二轮主机回归，覆盖第一轮结束后 RESET/START 再次收到 ARM；未改变比赛流程、TIM6、电机默认 PID、USART3 或底盘调度。
- 验证：`node viewer/build.cjs`、`node viewer/test.cjs`、`tests/ulog/run.ps1 -Compiler D:\minGW\mingw64\bin\gcc.exe`、`tests/race/run.ps1 -Compiler D:\minGW\mingw64\bin\gcc.exe`、`git diff --check` PASS。Keil/BT10 实车连续测试 NOT_RUN。


## 2026-11-22：四轮 M/T 混合测速改造

- 保留 TIM2/TIM3/TIM4/TIM5 的 TI12 编码器模式；使用编码器 CH1 的 EXTI 上升沿配合 Cortex-M4 DWT `CYCCNT` 记录高精度边沿时间，ISR 不做浮点运算。
- 在 `Motor_Update` 增加可配置 M/T 滞回：默认 5 ms 窗口 `<=2` 计数进入 T 法、`>=4` 计数回到 M 法，边沿超时 120 ms 判零，异常周期回退 M 法；修正 16 位/32 位计数器跨界差分。
- 未修改 PID、前馈、死区、输出限幅、目标斜坡、PWM、编码器方向、底盘运动学或比赛状态机。
- 新增主机合成测试 `tests/motor_mt/test_mt.py`；Race/ULog 回归与 Keil ArmCC Rebuild 均通过。实机测速质量、EXTI 边沿完整性和阈值标定仍需人工验证。


## 2026-11-22：修复 PID_TEST 回复在日志拥堵时丢失

- `PID_TEST` 的 `READY`、`NOT_READY`、`STARTED`、`STOPPED` 和 `STATUS` 回复改为可靠排队，UART 队列暂满时保留并重试，不再静默丢包。
- 网页对 RESET/STOP/STATUS 回复增加 2 秒超时提示；超时会明确指出没有收到车辆应答，不再显示无限等待。
- 验证：`node viewer/build.cjs`、`node viewer/test.cjs`、`tests/ulog/run.ps1 -Compiler D:\minGW\mingw64\bin\gcc.exe`、`git diff --check` PASS。未烧录，BT10 实车验证 NOT_RUN。

## 2026-11-22：修复 PID 高频会话 ARM 握手被整车日志拥堵阻塞

- PID 高频会话期间暂停同一 USART2 上低优先级的 43 列整车日志，保留 200 Hz 二进制 PID 实时帧，避免 230400 波特率下队列持续拥堵。
- `PID_ARMED` 改为主循环可重试的握手帧；有效的 `@PID START` 不再因瞬时队列不足被静默丢弃。停止 PID 会话时清除待发送握手状态。
- 未修改比赛状态机、TIM6 电机节拍、底盘目标或默认 PID。未烧录，BT10 实车连续测试仍需人工验收。
- 验证：`tests/ulog/run.ps1 -Compiler D:\minGW\mingw64\bin\gcc.exe` PASS；`git diff --check` PASS。

## 2026-11-22：取消 PID_Test 停车自动上传并解除连续测试阻塞

- 正式固件默认关闭 `ULOG_PID_PARKED_UPLOAD_ENABLE`。PID_Test 运行期间仍发送 200 Hz BT10 实时帧，网页持续归档；动作终止后直接发送 `#BTLOG,END`，不再等待最多 2000 条停车缓存。
- 保留 `ULOG_PID_PARKED_UPLOAD_ENABLE=1` 的主机兼容构建，仅用于旧协议解码和缓存回归，不参与正式固件行为。
- 手动停止实时采集时，网页等待 PID_Test 的 STOPPED 应答再释放下一轮门控；非运动状态下的普通 STOP 可立即结束网页实时会话，迟到帧仍可归档。
- READY 状态仍要求日志和 PID 实时采集已设防，避免无采集时误启动；终态不再把已停止采集报告为运行期采集故障，允许直接 `TEST_RESET`。
- 验证：`tests/ulog/run.ps1`、`tests/race/run.ps1`、`node viewer/build.cjs`、`node viewer/test.cjs`、`git diff --check` PASS。未烧录，BT10 连续多轮与实车验收 NOT_RUN。

## 2026-11-22：增加 BT10 在线速度环控制配置写入

- `Motor_t` 保留默认宏值作为初始化，并增加运行时速度环周期窗口、积分限幅、输出限幅、死区补偿和前馈增益；TIM6 1 ms 电机更新与底盘 10 ms 调度不变。
- 新增兼容命令 `@PID CONFIG <id> <revision> <axis> <period_ms> <integral_max> <output_max> <deadzone> <ff_gain>`。只允许 FL/FR/RL/RR 速度环，周期限制 1…20 ms 且为整数，输出/积分/死区/前馈均做范围校验；停车、零输出、低速连续 500 ms 和版本校验沿用原门控，参数只写 RAM。
- 网页 PID 页增加单轮控制配置和四轮统一配置的一键写入，并对每轮读回、版本和最终值复核；旧 `@PID SET/GET` 保持兼容，位置环仍只写 Kp/Ki/Kd。
- 主机验证：`tests/ulog/run.ps1`、`tests/race/run.ps1`、`node viewer/build.cjs`、`node viewer/test.cjs`、`git diff --check` PASS；UV4 命令返回 0，PID_Test 输出已更新。BT10 实机写入、参数效果和比赛机械验收 NOT_RUN。


## 2026-11-22：增加伯德图专用独立测试动作

- PID_Test 新增可选 `APP_PID_TEST_FREQUENCY=1`：固定正向工作点叠加四个与 1024 点/5 ms
  频谱窗对齐的多正弦分量；4 s 预热、40.96 s 激励、2 s 停车，避免跨零和大行程。
- 默认比赛和原三档/creep动作不变；频域宏与creep互斥，反向要求独立构建和独立CSV。
- 文档说明宏设置、采集顺序、目标来源确认和不能拼接方向。固件编译、烧录、BT10传输和
  实车运行均未执行。

## 2026-11-21：伯德图与非参数频域PID初选

- 现有viewer.js/index.html加入参考互谱比频响、两半相干性/一致性、单方向小扰动门控与伯德图。
  不把闭环Y/R当电机、不用一次FFT比值或现有一阶拟合代替实测频率证据。
- 离散PI相位整形及有界P/I搜索保留Kd，带内相位余量/敏感度与预设压力检查后才可人工填入。
  频域初选独立于时域模型，原AI提案和固件停车写入/读回保持既有门控；不自动开车或写参。
- 新增已知离散系统幅相/延迟恢复、正向初选、噪声/工况变化/频带不足/数据缺口与UI来源确认回归。
  测试初次暴露密集确定性多正弦的Hann泄漏，以及带外单频噪声不能测试带内相干性的问题；
  夹具改为间隔激励频点上核对解析频响、独立宽带噪声，修正后重跑，不放宽实车门控。
- 同步生成v3/v4网页；实车11512帧只读复核，四轮均未形成可靠频带，不声称整定成功。
  PASS：node viewer/build.cjs、node viewer/test.cjs完整主机回归、JS语法、git diff --check。
  无固件/默认PID/硬件配置改动；实车频域初选效果、浏览器视觉与真实通信验收NOT_RUN。

本文件记录 AI 参与的工程维护变更。提交记录只描述已经落地的内容；实机验证状态以 `docs/PROJECT_STATE.md` 和 `docs/HARDWARE_VERIFICATION.md` 为准。

## 已有重构记录

- `25a4b84`：建立架构基线、模块职责和重构前后对照文档。
- `9a78477`：将视觉通信与数字圆环控制解耦，保留旧二维码和 `#SEQ` 兼容。
- `37b1865`：让主机测试自动发现 GCC，并支持显式配置编译器。
- `4aa031f`：整理历史资产，清理死代码和测试桩。
- `791c252`：补充架构、接口和验收文档。
- `a59690b`：修正文档尾部格式，保持验收报告可读。

## 长期维护系统

- `a3a4e30`：新增根目录 `AGENTS.md`，规定上下文恢复、最小修改、测试状态、硬件参数保护和本地提交规则。
- 当前维护单元：新增 `docs/PROJECT_STATE.md` 和本日志，记录真实工程状态、风险、测试限制和下一位 AI 的交接信息。
- 当前维护单元：新增 `docs/ARCHITECTURE.md` 和 `docs/DECISIONS.md`，固定目录职责、实时链路、状态机、UART/底盘控制权和长期设计决策。
- 当前维护单元：新增 `docs/HARDWARE_VERIFICATION.md` 并更新 `README.md`，集中记录实机验收边界和长期维护入口。
- `54e31cd`：从 `MDK-ARM/GongChuangSai.uvprojx` 移除仅含注释的 `Hardware/main_example.c` 无效引用，保留历史文件但不再参与正式构建。
- 当前维护单元：同步旧验收文档中的 Keil 引用统计和工程清理说明，使其与当前 76 个引用一致。
- `673abab`：首次确认 GitHub 远程仓库和开发分支权限，将本地 `refactor/architecture-v2` 推送并验证两端 SHA 一致；新增 `tools/commit_and_push.ps1`，并更新自动提交/推送规则与版本同步状态。
- `a00371d`：修正自动同步脚本对 Git 正常推送输出的显示，并记录首次脚本驱动的 `SYNC PASS`。
- 当前维护单元：验证自动同步脚本的成功、敏感文件拒绝和无变化 `NOOP` 场景；`tests/race`、`tests/ulog` 和脚本语法检查均通过。
- 当前维护单元：将 `app_mode.h` 和 `race_config.h` 物理迁移到 `Config/`，同步 Keil 工程路径、IncludePath、主机测试 IncludePath 和相关文档；控制算法、引脚、PID 与配置参数未修改。

## Config 迁移最终验收（2026-11-17）

提交：本次文档验证提交（不在提交内容中自引用当前 SHA）
范围：`tests/race/run.ps1`、`tests/ulog/run.ps1`、`MDK-ARM/GongChuangSai.uvprojx`、`docs/PROJECT_STATE.md`
原因：完成 Config 迁移阶段的最终电脑端验收，确认不进入下一阶段迁移。
验证：`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS；Keil 工程 76 个文件引用、路径存在性、重复引用和 `../Config` IncludePath 静态检查 PASS；Keil/Arm BUILD SKIP（工具链不存在）。
实机：NOT_RUN；Config 阶段标记为 COMPLETE。

## Keil 编译与自动测试验收（2026-11-17）

提交：本次编译验收文档提交（不在提交内容中自引用当前 SHA）
范围：`docs/PROJECT_STATE.md`、`docs/CHANGELOG_AI.md`
原因：记录已定位的 Keil/Arm 工具链、命令行编译结果和主机测试结果。
验证：`D:\keil\UV4\UV4.exe -b MDK-ARM\GongChuangSai.uvprojx -j0 -o <build-log>` PASS；ArmCC V5.06 update 5 (build 528)，0 Error、0 Warning；`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS。
实机：NOT_RUN；未执行烧录和硬件在线调试，未修改业务代码。

## Control 阶段：Motor 模块迁移（2026-11-17）

提交：本次 Motor 迁移提交（不在提交内容中自引用当前 SHA）
范围：`Hardware/Motor.c`、`Hardware/Motor.h` → `Control/Motor.c`、`Control/Motor.h`；Keil IncludePath；race/ulog 测试 IncludePath；架构文档
原因：按 Control 层物理迁移计划整理轮毂电机速度环模块。
验证：`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS；迁移路径、旧路径清理、Keil 文件引用和 `../Control` IncludePath 静态检查 PASS；`git diff --check` PASS。
实机：NOT_RUN；未修改函数接口、PID、硬件参数或控制算法。

## Control 阶段：Mecanum chassis 模块迁移（2026-11-17）

提交：本次 Mecanum chassis 迁移提交（不在提交内容中自引用当前 SHA）
范围：`Hardware/mecanum_chassis.c`、`Hardware/mecanum_chassis.h` → `Control/mecanum_chassis.c`、`Control/mecanum_chassis.h`；Keil 工程路径；架构和 IMU/圆环文档路径
原因：按 Control 层物理迁移计划整理麦轮运动学、里程计和位置 PID 执行模块。
验证：迁移路径、旧路径清理、Keil 文件引用和主机 IncludePath 静态检查 PASS；待本单元完成后运行 `tests/race/run.ps1`、`tests/ulog/run.ps1` 并记录结果。
实机：NOT_RUN；不修改运动学、位置 PID、轮径、轮距或函数接口。

## Control 阶段：Navigation 模块迁移（2026-11-17）

提交：本次 Navigation 迁移提交（不在提交内容中自引用当前 SHA）
范围：`Hardware/nav.c`、`Hardware/nav.h` → `Control/nav.c`、`Control/nav.h`；Keil Control 分组；IMU 和项目文档路径
原因：完成 Control 层指定的导航辅助模块物理迁移。
验证：`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS；Keil 工程 76 个文件引用、Control 分组 6 个文件、路径存在性和重复引用静态检查 PASS；Keil 命令行编译 PASS，ArmCC V5.06 update 5 (build 528)，0 Error、0 Warning。
实机：NOT_RUN；不修改导航算法、阈值、硬件参数或函数接口。

## Control 阶段完成（2026-11-17）

本阶段指定的 `Motor.c/h`、`mecanum_chassis.c/h` 和 `nav.c/h` 均已迁移到 `Control/`，Keil 工程已拆出独立 `Control` 分组，主机测试依赖已加入 `-IControl`。本阶段完成后停止，未开始第三阶段 BSP 迁移。

## Control 反向依赖解除（2026-11-17）

提交：本轮待提交，提交后不在长期文档中自引用当前 SHA
范围：`Control/nav.c`、`Control/nav.h`、`Control/mecanum_chassis.c`、`Control/mecanum_chassis.h`、`Hardware/app_runtime.c`、`Hardware/app_square.c`、`Hardware/display_nav.c`、`Hardware/display_nav.h`
原因：解除 Control 对 `app_imu.h` 和 `bsp_oled.h` 的反向依赖，保持姿态、复位和调试显示行为。
验证：Control 无上述两个头文件或对应 IMU 调用；`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS；`git diff --check` PASS；Keil 完整编译 PASS（ArmCC V5.06 update 5，0 Error、0 Warning）。
实机：NOT_RUN；未修改 PID、运动学、IMU 算法、TIM6 周期、UART 或安全门。

## 记录格式

后续每个独立单元使用以下字段追加：

```text
提交：<commit id>
范围：<文件或模块>
原因：<问题或目标>
验证：<命令及 PASS/FAIL/SKIP/NOT_RUN>
实机：<NOT_RUN / 已完成的具体硬件验证>
```

## PID Burst 独立分析（2026-11-20）

提交：本轮待提交，提交后不在长期文档中自引用当前 SHA
范围：`tools/bt10_ble_receiver.py`、`tools/BT10_BLE_RECEIVER.md`、`viewer/index.html`、`viewer/viewer.js`、`viewer/viewer.css`、`viewer/test.cjs` 及生成的 v3/v4 页面
原因：为停车后上传的高频电机内环数据提供独立接收、保存和分析路径，避免把高频样本混入 20 Hz ULog43 任务日志。
内容：接收 `#BTLOG,PID_BEGIN/PID/PID_END`，保存同名 `.pid.csv`；网页 PID 页面支持四轮目标/实际/输出字段，计算 IAE、ISE、峰值超调、稳定时间、尾段稳态误差和输出饱和占比，并生成有边界的人工候选参数。候选不会自动下发车辆。
验证：`node --check viewer/viewer.js`、`node viewer/build.cjs`、`node viewer/test.cjs`、`python -m py_compile tools/bt10_ble_receiver.py`、接收器 `--help`、`git diff --check`：`PASS`。
固件/实机：STM32 高频环形缓存和停车后 BT10 分批上传尚未接入正式固件；230400 吞吐、BLE 连接稳定性、缓存容量和实车验证：`NOT_RUN`。

## 本地 AI 辅助调参（2026-11-20）

提交：本轮待提交，提交后不在长期文档中自引用当前 SHA
范围：`viewer/index.html`、`viewer/viewer.js`、`viewer/viewer.css`、`viewer/test.cjs`
方法依据：参考 WPILib SysId 的分段试验思想、Arduino PID AutoTune 的继电反馈风险边界、IMC-PI/FOPDT 初值思想，以及 SciPy/Optuna 类离线无梯度搜索的安全约束；本项目未复制第三方代码。
内容：增加低速模式和“保留前馈”选项；对 Burst 低速低误差样本做前馈斜率/偏置诊断；根据超调、稳定时间、饱和和稳态误差给候选排序、评分、置信度和解释。候选变化受边界限制，AI 只做本地可解释推荐，不联网、不写 Flash、不在比赛态下发参数。
验证：网页语法、构建、Burst 解析/指标、候选边界和 AI 排序断言：`PASS`。
限制：当前 Burst 只有总输出时仍无法完全分离前馈、PID、kick 和限幅；真正自动辨识需要记录各项控制分量，并在停车/台架模式完成低速正反向、横移、旋转和负载复测。

## DeepSeek 本地复核代理（2026-11-20）

提交：本轮待提交，提交后不在长期文档中自引用当前 SHA
范围：`tools/deepseek_pid_proxy.py`、`viewer/index.html`、`viewer/viewer.js`、生成的 v3/v4 页面
内容：增加仅绑定 `127.0.0.1` 的本地代理。网页先运行本地确定性算法，再把结构化指标和候选交给 DeepSeek 做排序与解释；密钥只从 `DEEPSEEK_API_KEY` 环境变量读取，不写入源码、网页、日志或 Git。代理强制返回人工确认标志，不能写入车辆。
使用：`$env:DEEPSEEK_API_KEY='新的密钥'; python tools/deepseek_pid_proxy.py`，然后在网页 PID 页面点击“调用 DeepSeek 复核”。
安全边界：浏览器无法连接代理、密钥缺失、返回格式错误或模型不可用时，保留离线建议；真实 API 调用、费用、网络稳定性和实车参数验证：`NOT_RUN`。

补充：网页 PID 页面现在提供代理地址、连接检查和“调用 DeepSeek 复核”按钮。连接检查调用本机 `/health`，只有确认代理和密钥已配置后才启用复核按钮；浏览器不会启动后台 Python 进程。

补充：新增 `tools/start_deepseek_pid.ps1`，检查环境变量后后台启动代理并打开 `kart_log_view_mecanum_v4.html`，用于简化本机启动流程。
补充：启动脚本现在同时读取当前进程和 Windows 用户级 `DEEPSEEK_API_KEY`，自动选择 `python`/`py`，并等待健康接口最多 3 秒，减少双击启动失败。

## App 阶段：比赛业务模块物理迁移（2026-11-18）

提交：本轮待提交，提交后不在长期文档中自引用当前 SHA
范围：`Hardware/` 下 12 对业务源文件迁移到 `App/`；`MDK-ARM/GongChuangSai.uvprojx`；`tests/race/run.ps1`；`tests/ulog/run.ps1`
原因：建立独立 App 物理目录，保持公开接口、比赛状态机、协议、控制参数和实时周期不变。
验证：`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS；Keil 工程 77 个文件引用、路径存在性和重复引用检查 PASS；UV4/ArmCC 完整构建 PASS（0 Error、0 Warning）；`git diff --check` PASS。
实机：NOT_RUN；`app_stepper_drive.c`、`bsp_d36_cmd.c`、`bsp_ulog.c`、`vision.h` 对 App 的既有反向依赖保留为后续解耦风险。

## Hardware 阶段：职责整理与依赖优化（2026-11-18）

提交：本轮待提交，提交后不在长期文档中自引用当前 SHA
范围：`Hardware/bsp_ulog.c/.h`、`Hardware/vision.c/.h`、`Hardware/bsp_d36_cmd.c/.h`、`Hardware/app_stepper_drive.c`、`Config/stepper_config.h`、`App/app_runtime.c`、`App/app_stepper_openloop.h`、测试和 Keil 工程引用
原因：解除明确的 Hardware→App 反向依赖，保留硬件资源、协议、日志通道和实时周期。
验证：`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS；Keil UV4/ArmCC 完整构建 PASS（0 Error、0 Warning）；工程路径/重复引用、Hardware→App 依赖和 UART 回调唯一性检查 PASS；`git diff --check` PASS。
实机：NOT_RUN；未修改 IMU 底层驱动、Motor、TIM6/TIM8、UART 资源、GPIO/PWM/编码器映射或控制参数。

## 网页调试台迁移衔接文档（2026-11-18）

提交：本轮待提交，提交后不在长期文档中自引用当前 SHA
范围：`docs/AI_HANDOFF.md`、`docs/PROJECT_STATE.md`
原因：为迁移到另一个工程提供可直接接续的网页文件清单、构建方式、交互能力、ULog43 通道定义、运动学假设、限制和验证边界。
验证：`node viewer/build.cjs` PASS；临时使用 `field_assets/logs/log0_kart.csv` 运行 `node viewer/test.cjs` PASS；`git diff --check` PASS。
实机：NOT_RUN；本单元只新增迁移文档，没有修改固件或网页业务代码。

## OpenMV 边走边扫二维码（2026-11-18）

提交：本轮待提交，提交后不在长期文档中自引用当前 SHA
范围：`App/app_race.c`、`App/race_fsm.c/.h`、`Hardware/vision.c/.h`、相关 race 主机测试
原因：让二维码搜索任务在路线 `MOVE` 期间异步运行，保持里程计导航连续，并补充扫描失败向 App 的安全故障传递。
验证：`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS；UV4/ArmCC 完整构建 PASS（0 Error、0 Warning）；Keil 工程引用、USART3 回调唯一性、USART2/TIM6 未改和 `git diff --check` 检查通过。
实机：NOT_RUN；二维码搜索段几何和摄像头安装参数 NEED_CONFIRMATION，OpenMV 通信与底盘运动仍需实机验收。

## BT10 BLE 日志链路（2026-11-19）

提交：本轮待提交，提交后不在长期文档中自引用当前 SHA
范围：`Hardware/bsp_ulog.c/.h`、`Hardware/bsp_uart_router.c`、`Core/Src/stm32f4xx_it.c`、`tools/bt10_ble_receiver.py`、`tools/BT10_BLE_RECEIVER.md`、`viewer/`、日志测试
原因：用 BT10 BLE GATT 替代 USART2 日志发送链路，Windows 保存 CSV，运行中只读并支持网页实时查看。
验证：`tests/ulog/run.ps1` PASS；`tests/race/run.ps1` PASS；`node --check viewer/viewer.js` PASS；`node viewer/test.cjs` PASS（使用 `field_assets/logs/log0_kart.csv`）；Python `py_compile` 和 `--help` PASS；`git diff --check` PASS。
实机：BT10 BLE 连接、GATT 特征、WebSocket 实时联调、烧录和整车流程验收 `NOT_RUN`；Keil 完整编译待执行。

### 兼容性结论补充

- BT10 继续发送 ULog43 数值行，既有网页解析、vx/vy、位移、轨迹、波形和 43 列 CSV 导入保持兼容；旧 ULog26 仍需转换，转换补零列不代表真实测量。
- 与 TF 卡相比，BT10 是无线实时通道，文件保存发生在网页 IndexedDB 或 Windows 接收器的电脑硬盘，车辆脱离电脑/接收端后没有车载持久副本；BLE 断链期间的数据无法补回。
- `#BTLOG,END` 只表示 BT10 接收端和网页会话结束，不等同于 TF 卡文件系统 close。旧 BT10 APP 控制协议、USART3 视觉协议、ULog43 日志格式彼此独立；当前不会把旧控制帧自动转换成日志行。
- 以上为代码和主机测试结论，真实 BT10 长时间传输、断链恢复及整车结束时序仍为 `NOT_RUN`。

## 双启停区二维码扫描运动流程（2026-11-20）

提交：本轮待提交，提交后不在长期文档中自引用当前 SHA
范围：`App/app_race.c`、`App/race_fsm.c/.h`、`Config/race_config.h`、`Hardware/vision.c/.h`、OpenMV `main.py`、race 测试
原因：废弃旧版按扫码次数判区和 180°反扫，改为赛前人工选区、两条固定路线和公共汇合点；保留现有位置环、异步 QR 接收和 V4 交付确认。
验证：`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS；UV4/ArmCC PASS（0 Error、0 Warning）；OpenMV `py_compile` PASS；`git diff --check` PASS。
安全边界：场地绝对坐标转换、路点、摄像头安装、OpenMV 通信和整车动作尚未实机验证；`RACE_QR_FIELD_FRAME_CONFIRMED` 默认关闭，相关项目为 `NEED_CONFIRMATION`/`NOT_RUN`。

## 二维码后的原料区导航与视觉对准（2026-11-20）

提交：本轮待提交，提交后不在长期文档中自引用当前 SHA
范围：`App/app_race.c/.h`、`Config/race_config.h`、`Hardware/vision.c/.h`、`tests/race/test_uart.c`、长期状态文档
原因：在既有二维码路线完成后增加公共汇合点到原料区的非阻塞导航、相机准备安全门、JOB40 圆盘事件/微调和 JOB41 固定抓取位事件/微调，阶段终点不启动抓取。
验证：`tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS；OpenMV `py_compile` PASS；UV4/ArmCC 完整构建 PASS（0 Error、0 Warning）；`git diff --check` PASS。
安全边界：自动流程默认关闭；相机开环步数、俯仰舵机映射、圆盘/抓取位矩阵和 `GRIP_TARGET_CALIBRATED` 仍需实机确认，未完成时自动流程拒绝执行；实机验证 NOT_RUN。

## 比赛任务函数式架构规范同步（2026-11-20）

提交：本轮待提交，提交后不在长期文档中自引用当前 SHA
范围：`docs/RACE_ARCHITECTURE_RULES.md`、`AGENTS.md`、`docs/ARCHITECTURE.md`、`docs/DECISIONS.md`、`docs/PROJECT_STATE.md`
原因：将用户指定的 GongXun2025 任务函数式业务组织风格纳入长期规则，保留当前 STM32 非阻塞 Poll、TIM6 实时控制和既有底层接口。
验证：本轮为文档-only；链接检查和 `git diff --check` 执行后记录结果；主机测试、Keil 编译和实机验证 `NOT_RUN`。
边界：规范是未来开发约束，不代表当前 AppRace、RaceFsm、PickFsm 或视觉流程已经完成目标重构；未修改任何固件源码、工程配置或硬件参数。
## 2026-11-20

- 修复 `tools/start_deepseek_pid.ps1` 在未配置环境变量时静默退出的问题。
- 启动时使用隐藏输入临时 DeepSeek key，key 只通过当前进程环境变量传给代理，不写用户环境变量、网页或仓库。
- 增加 Python、端口占用、代理立即退出和 `/health` 检查提示；失败时等待用户按 Enter，避免双击后窗口瞬间关闭。
- 重复启动时若 8787 已是健康的本地代理，则直接复用并打开网页。
# 2026-11-20

- 新增可选的 1 kHz 电机内环 PID Burst 采样：TIM6 只写固定大小环形缓冲，主循环复用 ULog USART2 非阻塞发送队列输出四轮目标/实际/输出数据。
- Burst 默认关闭，满载仅丢样本并记录 `g_ulog_pid_burst_overrun`，不会阻塞比赛控制；输出协议为 `#BTLOG,PID_BEGIN`、`#BTLOG,PID`、`#BTLOG,PID_END`。


## 2026-11-20：20 秒 PID 诊断链路

- 将试验性 256 帧发送环替换为 100 Hz×2000 帧独立定点记录区，新增 200 Hz、36字节 CRC
  二进制实时通道和停车500ms后的记录上传。TIM6 1ms 调度、Motor 5ms 内部PID窗口和底盘10ms环不变。
- USART2 匹配 BT10 230400 8N1，日志IRQ优先级5；主循环非阻塞发送、保留普通ULog空间，
  队列饱和只降实时上传，不清空记录。采集默认未启动、显式停车开始，不控制车辆或写参数。
- 现有UART路由接入USART2有界接收队列；BEGIN/END与整车END排序，显式停止仅停止采集。
- 网页增加四轮目标/实测/总输出曲线、启停、下载、20秒协议自测、统计和仓库PID入口；
  Python增量组包、CRC恢复、兼容CSV与WebSocket、独立PID文件编号与统计保存。
- PASS：ULog和生产异步队列饱和、跨语言协议与分片、网页回归、race回归、Keil构建；
  NOT_RUN：实车通信、最坏ISR耗时、持续200Hz蓝牙、机构视觉并发与参数效果。未烧录。


## 比赛流程和日志正确性检查（2026-11-21）

- 修改既有 Hardware/bsp_ulog.c：修复低速车体速度被整数格式化为0；ch10～13保留4位小数，
  ch37右后轮目标统一保留1位小数，保持ULog43列数/字段位置及原有资源和调度。
- tests/ulog/test_ulog.c 增加正负低速、四轮目标/实际速度的真实CSV反解析回归，先复现失败后修复通过。
- docs/PROJECT_STATE.md 第24节记录比赛默认标定门、局部DONE停录、原料流程入口不通、公共点直接夹取、
  故障后实际轮速冻结可能阻止PID补传，以及子任务可观测性不足。未扩写或启用未标定比赛任务。
- PASS：ULog、race、网页回归、JS/Python语法、Keil0错误0警告、git diff --check。
  网页读取共享二进制夹具的并行竞争曾FAIL，顺序重跑PASS；测试不得并行读写同一夹具。
- NOT_RUN：烧录、真实GATT/TF、TIM6耗时、故障停车补传及全比赛验收；硬件待办同步到验收记录。


## 最小修复：故障/取消后PID补传（2026-11-21）

- App/app_runtime.c 只在终止故障/取消状态确认四轮目标、滤波目标和输出全部为0；
  Hardware/bsp_ulog.h/.c 传递内部确认，并仅在最终停录请求后允许替代冻结轮速完成补传。
- 复用500ms连续等待；确认撤销后计时复位；正常采集与比赛控制流程不变，无控制恢复或伪造零速。
- tests/ulog/test_ulog.c、run.ps1 增加冻结300 pulse/s、FAULT/ABORTED、门控撤销、提前上传拒绝和END回归。
  先复现FAIL，再修复PASS；ULog、race、网页回归、Keil0错误0警告、git diff --check均PASS。
- docs/PROJECT_STATE.md、HARDWARE_VERIFICATION.md 同步修复与实机NOT_RUN边界；未烧录。


## 持续PID实时流与滚动缓存解耦（2026-11-21）

- Hardware/bsp_ulog.c/.h：移除缓存满自动停止，复用2000帧环形缓存，显式停止后按时间
  顺序上传最近20秒，新增正常覆盖统计；普通ULog43/停车门控/终止补传与比赛控制保持不变。
- viewer/viewer.js、index.html及根目录v3/v4：持续采集按钮、累计实时帧数、30秒协议自测、
  完整实时与停车缓存分别导出；仓库v2兼容旧记录、事务分段保存及失败重试，移除全量raw副本。
- tests/ulog、viewer/test.cjs：360秒72006帧与序号回绕、最后20秒、旧仓库升级/分段/重试/
  新会话END导出与删除回归；同步更新BT10使用说明和项目状态/硬件验收边界。
- PASS：ULog/race、C→Python/JS、网页回归、JS/Python语法、Keil0错误0警告、git diff --check。
  网页初次使用旧20秒断言FAIL，更新30秒预期后PASS。静态RAM增加8字节；未烧录。
- NOT_RUN：BT10真实持续吞吐、浏览器实测、TIM6最坏耗时、整车视觉机构并发与长期保存配额。


## 在线PID参数与每轮真实基准（2026-11-21）

- 现有AppRuntime、Motor只读接口、bsp_ulog接通七通道实际参数GET/带版本SET；应用层停车
  门控、单通道原子修改与历史复位；采集/待上传拒绝写，END后显式应答不重启比赛或日志。
- 网页七组读取、单通道编辑、候选填入、SET后GET核对、上组回滚/本机保存值重应用；
  20字节GATT发送串行，断线/超时不自动重复写入。位置环支持手动写，禁止套用速度环候选。
- 采集添加真实PID_USED快照，网页/Python实时和停车导出保留；所选轮子候选和DeepSeek复核
  使用真实记录基准、周期、前馈上下文，不再把手填值/四轮平均当作该轮实际参数。
- PASS：ULog/race、实际运行层代码及常量主机测试、异步SET回复保留、跨语言协议、网页端到端
  读写/不匹配/超时/回滚、JS/Python语法、Keil0错误0警告、git diff --check。
  初次GET/READ匹配错误与测试桩/告警FAIL已修复并重跑PASS。
- 默认PID、前馈、资源、比赛流程不变，不写Flash、不烧录；实车GATT/时序/参数效果均NOT_RUN。
  未纳入工作区原有比赛配置/工程排版与未跟踪CSV；详见PROJECT_STATE第27节。

## PID辨识和DeepSeek证据分析v2（2026-11-21）

- 替换固定比例/旧日志重复扣分：带延迟ARX和输出误差辨识、60/20/20独立验证、训练尺度归一化、
  实测反馈控制器审计、实际PID/前馈/kick/限幅闭环重放、SIMC种子与局部搜索、有限扰动检查。
- 修复减速超调/短暂稳定/慢目标漂移误判，明确时间质量；新增所选轮子的文件曲线/预测叠加和
  正反向/零目标/停滞证据，候选各算自身结果。模型失败保留原参数，不制造“高分最优PID”。
- AI代理v2传递真实配置、分段、时序包络和验证结果；允许有界提案，经本地仿真才可填入，
  不再由AI重打分。升级代理健康版本及已验证旧进程处理，保留既有密钥管理和停车写入流程。
- 只读核对用户4133帧实车日志，FR/RL饱和13.43%/15.12%，控制器重放基本吻合，四轮简化
  模型独立验证均失败；不声称已得到可靠最优参数。原始CSV未入库，未改固件和比赛流程。
- 联网查阅GEKKO/SysIdentPy/python-control/simple-pid/继电整定/PidTuner/SIMC公开资料，
  参考来源及完整方法、限制、操作步骤更新至BT10说明；独立实现，无新第三方依赖。
- PASS：ULog/race、已知延迟/噪声模型、数据/模型拒绝、逐候选预测、真实文件、AI模拟提供者
  及跨语言证据、提案范围/迟到/转义、网页/仓库/参数通信、JS/Python/PowerShell语法与diff检查。
  旧网页候选数量断言及PowerShell中文管道断言初次FAIL，修正后PASS；诊断JSON读取编码已修正。
- NOT_RUN：新参数实车效果、浏览器/GATT、代理进程迁移、付费DeepSeek请求；本次无固件修改，
  Keil NOT_RUN，未烧录。用户原有三个未提交文件保持不变。

## 四轮PID统一输入和一键写入（2026-11-21）

- 既有PID页支持一组参数填四轮或直接编辑四行，一键依次写入并逐轮/整组版本读回；
  载入四轮实际值、本机保存值、各轮上次写入前值都只填表，明确RAM生效及复位重应用。
- 复用固件协议与停车门控，全部输入和四轮预检通过后才发SET；失败停止后续写入，
  清除可能过期的读回值，报告部分/未知结果，无自动重试/回滚，不声称固件原子批量。
- 补充逐轮实测及换地面/载重后重验证要求，候选预测不能替代场地验收；原日志模型仍不合格。
- PASS：构建/JS语法、ULog/race、网页与真实CSV回归，四轮输入/预检/串行读写/保存、
  拒绝/ACK丢失/版本变化和最终复核异常测试、git diff --check。固件/比赛资源未改。
- Keil及真实BT10/新参数效果NOT_RUN；浏览器file://预览受工具协议限制SKIP，无绕过。
  用户原有三个未提交文件哈希不变，未新增/删除/移动正式文件，未烧录。

## 独立PID速度数据采集模块（2026-11-21）

- 按用户授权新增app_pid_test.c/.h及PID_Test Target；默认关闭且编译模式互斥，
  AppRuntime集中复用PE0、既有车体系速度控制、IMU健康和日志，不修改比赛执行器。
- 默认0.03m/s纵向20秒三组正/零/反/零；单轴单档一次，终态锁存至复位。
  可配置横向、0.06/0.09及独立极低速4秒平台，不改变PID/前馈/斜坡/测速/资源/调度。
- 采集设防与物理按键联锁；取消、总超时、IMU/主循环/反馈/采集中断停止。
  测试运行不会冒充停车；终止后继续真实测速，普通停车500ms门控结束/补传，无伪造比赛状态。
- 复用原PID参数和日志协议，状态/原因用现有快照；操作与人工元数据见BT10说明。
  增补既有ULog测试，无新增正式测试目录/脚本；架构、决策、项目状态、硬件验证记录同步更新。
- PASS：ULog/race回归、新序列/配置/回绕/故障/按键/日志/PID访问测试；UV4双Target Rebuild，
  0错误0警告；比赛编译日志/链接输入/Map隔离；引用/重复/硬件差异和git diff --check。
  早期极低速限速测试断言错误与uVision跨Target自动加入空对象分别FAIL，修复后重跑PASS。
- 原工作区race_config.h、工程原有排版及CSV保留且不混入提交；两个Stash不改。
  NOT_RUN：烧录、实车动作/漂移/蓝牙/停稳、TIM6最坏时序；不代替用户硬件验收或承诺模型通过。


## 2026-11-21：两米空间三档单方向测试动作

- 在原app_pid_test/app_mode中替换普通动作，新增方向与L/M/H可覆盖配置；
  默认0.015/0.030/0.045m/s，ABC三遍、54s激励/56s全程，名义位移1.62m、超时70s。
  原极低速诊断保留；未更改比赛、PID/前馈、硬件分配、周期与日志协议。
- 更新既有ULog测试及BT10使用说明、决策、项目状态、硬件待验收记录，无正式文件结构变化。
- PASS：ULog/race回归、非法档位/方向/时序/位移/安全及日志链路；Keil双Target完整Rebuild
  均0错误0警告，比赛Map无测试模块，git diff --check。初次总时长口算断言FAIL后纠正重跑。
- 原有race_config/uvprojx/CSV哈希不变且排除提交；不烧录、不驱动车辆。
  NOT_RUN：实车停车包络、低速/场地适用性、蓝牙持续吞吐、模型有效性、TIM6最坏耗时。


## 2026-11-21：PID建模与AI审查整改

- 仅修改既有网页算法/界面、AI代理/启动器、测试与文档；生成根目录v3/v4离线网页。
  修正先测速后输出仿真顺序，审计/仿真共用控制步骤；只用200Hz原样本整定，100Hz只诊断。
  绘图保持原时间戳；基准重放35%收紧为25%，模型独立25%/15%与原参数边界保持。
- 新增既有PID页的跨CSV冻结验证、分方向/速度测试误差与训练范围、异常帧和零反馈提示；
  外部失败拒绝候选，文件/验证切换使旧AI过期。有界P/D种子与坐标细化补充原网格/SIMC。
  DeepSeek v3限制基于未对齐/缺失重放/外部失败证据的提案；不自动写车或放宽分数。
- PASS：实际Motor.c GCC→JS 1600周期逐模块一致性、独立已知模型/外部验证/100Hz拒绝、
  两份用户CSV只读回归、完整网页/蓝牙/仓库/四轮写参、ULog/race回归、语法与diff检查。
  初次测试C桩换行转义编译FAIL，修复后完整重跑PASS。未改正式固件、默认PID/前馈或硬件。
- 原race_config.h、uvprojx、pid_burst_demo.csv哈希不变且不提交；未新增正式文件/目录。
  NOT_RUN：实车、真实代理升级/付费DeepSeek请求、跨物理试验效果、最坏中断时序；Keil未重跑。
  多轮统计不确定性、位置环自动建模和新参数效果连续学习尚需数据，未标为已完成。
# 2026-11-22

- PID_Test 新增独立开环 PWM 梯形死区扫描：每级增加 20、平台保持 1 s，正反向分别覆盖到 ±1000。
- 网页按编码器实际轮速计算每轮起动 PWM和匀速 PWM，结果仅填入建议值，不自动写车。
- 保留原动作 4 闭环低速停滞诊断，避免改变已有测试协议。

- `feat(pid-test): add BT10 controlled multi-action sessions`：新增 BT10 主循环测试命令、请求 ID 应答、五种预定动作、终态自动关闭高频流和无需 MCU 复位的安全 rearm；比赛模式和既有日志/PID协议保持隔离。
- PID 页面新增动作选择、准备/开始/停止/状态按钮，并在 `PID_ARMED` 后启动动作、`PID_END` 后提示下一轮。
- 验证：`tests/ulog/run.ps1` PASS；`tests/race/run.ps1` PASS；`node viewer/build.cjs`、`node viewer/test.cjs`、`git diff --check` PASS。Keil、BT10 实机和机械验收 NOT_RUN。
# 2026-11-22

- PID 网页增加在线四轮死区测量入口，复用安全的低速正反向诊断动作；上传完成后生成正/反向阈值估计并可逐轮填入现有死区补偿字段，未自动写车。
- PID 停车缓存上传增加帧数、百分比、速率、已用时间、ETA 和完成状态可视化；保持单缓存一致性，下一轮仍在 `PID_END` 后准备。
# 2026-11-22

- PID 调试网页新增 X/Y/TH 位置外环统一面板：可读取、逐组确认写入和一键清零。
- 准备下一轮收到 `READY` 后默认自动清零三组外环，避免位置环参与内环速度辨识；仅通过现有在线 RAM 参数协议生效，不修改比赛默认 PID。
- 完成网页构建、JS 语法和差异检查；真实 BT10 写参与实车验证待执行。
# 2026-11-22

- PID_Test 新增可调低速闭环死区验证动作（1…20 cm/s，前后/左右方向），通过 `@PID TESTCFG` 配置。
- 暂时关闭速度环 KICK 的运行时输出叠加，保留字段和协议只读信息为零，便于独立验证静摩擦/滑动摩擦补偿。

## 2026-11-23
- PID_Test 低速闭环新增四个麦克纳姆 X 型斜向方向（6~9），网页、固件解析、头文件说明和 ULog 主机测试同步。
- 斜向目标按合成速度分解到 X/Y 分量，未修改比赛流程、默认 PID、TIM6 或 UART 资源。

## 2026-11-23
- 新增 PID_Test 动作 7 自动低速死区辨识：当前死区起步、PWM 阶梯递增，检测运动后缓慢递减并由网页按实时速度估计稳定匀速死区。
- 动作仅存在于 PID_Test Target，不修改比赛流程、默认 PID、TIM6 或 UART 资源。

## 2026-11-23
- 修复自动低速死区动作 7 的 step=0 节拍 BUG，恢复 100 ms / 5 PWM 阶梯；开环输出写入增加中断保护。

## 2026-11-23：修复测试完成后的 NOT_READY 复位

- `Motor_Stop()` 现在同步清零 `actual_speed`，避免测试结束后保留上一轮反馈导致 `TEST_RESET` 永久返回 `NOT_READY`。
- 仍保留原有 500 ms 停车安全门；未修改比赛流程、默认 PID 或调度。

## 2026-11-23
- PID 高频实时日志新增 PID_VOLT 独立小帧，记录驱动 VIN 和主控 VIN（0.01 V），保持旧轮速帧兼容。
- 网页新增实时电压曲线，下载 PID CSV 增加 driver_voltage / oard_voltage 两列；旧 CSV 仍可导入。
- ADC 仍由 Vbat_Poll 约 10 Hz 更新，高频帧携带最近一次有效值，不伪装成 200 Hz 原始 ADC。


## 2026-11-24：PID_Test 终态停车与 NOT_READY 诊断修复

- 修正上一条通过 Motor_Stop 清零 actual_speed 的处理：保留真实测速，不伪造停车。PID_Test 非 RUNNING 时在原电机更新中使用零 PWM 开环测量路径，更新编码器但不让速度 PID 因残留反馈重新产生输出；每个 tick 后清除临时覆盖，运行中的闭环/开环动作及比赛模式不变。
- TEST_RESET 保留真实轮速、零目标/输出、500 ms 停车、IMU 和故障保护；返回 NOT_READY_RUNNING/IMU/FAULT/IMU_BIAS/NOT_STATIONARY/PARK_500MS/REARM 具体原因。原状态 2/原因 1 仅表示上一轮正常完成，不再冒充拒绝原因。
- 网页兼容旧 NOT_READY 与新细分状态，取消等待中的动作并解释实际条件；v3/v4 已重建。
- PASS：ULog 主机回归（含惯性滑行拒绝 RESET、真实停车后 READY、连续第二轮），race 主机回归，JS 语法/构建，网页新旧 NOT_READY 定向验证。测试桩首次缺 clearTimeout，补齐桩后定向重跑 PASS。
- FAIL：网页完整回归在 PID live CSV 导出解析处失败：此前电压扩展把表头增至 15 列，归档仍为 13 列；此问题不在本次复位修复范围，不能宣称网页全套通过。
- Keil 编译、烧录、实车 BT10 连续启停仍为 NOT_RUN；必须重新编译烧录 PID_Test 才能应用固件修复。

- 同步结果：标准 commit_and_push.ps1 实际执行后返回 SYNC FAIL，因工作区已有其他未提交功能变更而拒绝提交；本次未创建提交、未推送，不把混合历史改动捆绑提交。

## 2026-11-24：实时 PID 曲线纵坐标

- 速度、控制输出、电压三个实时图增加六个纵轴数值刻度及水平网格，曲线和刻度共用坐标变换；单位为 pulse/s、PWM、V。底部显示最新帧目标/实测速度、控制输出、驱动/主控电压，不冒充整车 cm/s 或电机电压。
- 仅修改 viewer/viewer.js，重建已有 v3/v4 HTML；不修改固件、协议、PID 或比赛流程。
- PASS：JS 语法、网页构建、绘图定向检查（负轮速、正负输出、电压刻度、最新值及有限坐标）、git diff --check。定向脚本初次有输入编码与空字段断言问题，修正脚本后通过。浏览器实机视觉及蓝牙验收 NOT_RUN。全套网页测试未重跑，前次 CSV 回归失败仍未解决。

- 本次同步：标准脚本因其他既有未提交文件返回 SYNC FAIL；未创建提交、未推送，纵轴修改保留本地。


## 2026-11-24：修复 PID 电压保存、回看与接收兼容

- 修复完整实时 PID CSV 的 15 列表头/13 列数据不匹配：仓库导出和当前缓存导出统一保留原 13 个轮速字段并附 driver_voltage、board_voltage；实际缺失写空，不伪造 0 V。保留 PID_USED 元数据。
- 电压按同会话最近已收到且不晚于轮速时刻的样本保持，最长 150 ms；不使用未来电压、不插值，新设防/会话结束/轮速时间倒退清除关联。分片日志逐行合并，历史导出不会依赖当前网页的电压缓存。
- 修复旧 15 列表头但缺电压两列文件的导入，旧 13 列仍支持；导入分析页新增独立电压画布，不依赖模型有效性。实时和文件图均保留纵轴/最新值；无数据明确提示。VIN 为供电电压，不是电机瞬时端电压。
- 网页协议自测额外生成 300 帧模拟电压（30 s、10 Hz），提示非实测。Python 电脑日志源接收器补充 kind=3 的 16 字节电压帧解码/CRC/转发与原始保存，原单独轮速 CSV 仍为旧格式，不声称该 Python 轮速文件已增加电压字段；网站仓库导出负责 15 列合并。
- 修改现有 viewer/viewer.js、viewer/index.html、viewer/test.cjs、viewer/README.md、tools/bt10_ble_receiver.py、tests/ulog/run.ps1，重建 v3/v4 HTML，未新增正式文件或修改车辆控制。
- PASS：ULog 主机完整回归及 Python 电压逐字节分片/值/CRC/恢复；网页电压 CSV、缺失/过期/重设防、旧格式恢复、导入绘图和模拟电压；360 s/72006 帧连续导出；网页其余模型/AI/IndexedDB/四轮写参/通信测试（运行时明确跳过不兼容的 C 控制器桩）；JS/Python 语法和网页构建。
- FAIL：原 node viewer/test.cjs 在通过 CSV 与 360 s 回归后，因此前 Motor.c 编码器实现已使用 CMSIS/EXTI，而测试 HAL 桩未提供这些定义，控制器一致性编译失败；该项未伪称通过。本次无固件修改；Keil、ADC 校准、真实 BT10/电脑日志源实车验收 NOT_RUN。

- 同步结果：标准脚本实际返回 SYNC FAIL，因工作区混有此前未提交固件/样式改动而拒绝提交；本次未创建提交或推送，修改保留本地。


## 2026-11-24：扩展可调低速闭环死区验证

- PID_Test 动作 6 的目标速度范围由 1–20 cm/s 扩展为 1–200 cm/s；速度仍只配置 PID_Test RAM，不改变比赛默认参数或比赛流程。
- 网页增加“运动时间”输入，范围 0.1–600 秒，默认 8 秒。配置命令扩展为 `@PID TESTCFG <id> <speed_cmps> <direction> <duration_ms>`；旧的三参数 TESTCFG 命令继续兼容并使用 8000 ms 默认值。
- 固件只在动作 6 的恒速阶段使用该时间，前后各保留 1 秒零速阶段；超时门随配置时间增加 5 秒。配置在运行中仍拒绝，速度/方向/时间越界返回 MALFORMED/REJECTED。
- 更新 app_pid_test、bsp_ulog 请求结构/解析、AppRuntime 调用、网页输入和 v3/v4 构建文件；没有改变其他动作、比赛协调层、TIM6 调度或电机默认 PID。
- PASS：`tests/ulog/run.ps1 -Compiler D:\minGW\mingw64in\gcc.exe`，覆盖 200 cm/s 接受、201 cm/s 拒绝、方向与原有低速配置；JS 语法和网页构建；`git diff --check`。Keil、烧录、200 cm/s 实车距离/安全和真实 BT10 验收 NOT_RUN。

## 2026-11-25：独立位置外环路线测试（动作 8）

- PID_Test 新增动作 8“位置外环路线测试”，复用 `Mecanum_SetPositionMode()` 和现有 X/Y/TH 位置环；支持前后、左右及四个 X 型斜向平移，网页可配置速度 1…200 cm/s、距离 1…1000 cm、最大时间 0.1…600 s。
- 新增 `@PID ROUTECFG <id> <speed_cmps> <direction> <distance_cm> <duration_ms>`，旧 `@PID TESTCFG` 保持兼容。路线目标从当前里程计位置生成，航向保持当前值；到达位置环完成条件或超时后停车并恢复原最大速度。
- 路线仍使用现有 43 列 ULog（目标/实际位置、误差、目标/实际轮速和输出），不增加列、不修改比赛流程；网页单独列出动作 8 和配置区。固件修改后必须重新编译并烧录 PID_Test Target；比赛 Target 不受影响。
- 主机网页、ULog、race 回归通过；Keil、BT10 实车路线、距离精度和机械安全验收为 NOT_RUN。

- 动作 8 不发送 `@PID START`，直接走普通测试命令；因此不会触发 PID Burst 对 43 列日志的让路机制，路线期间继续输出普通 ULog43。动作 0…7 仍按原高频 PID Burst 流程运行。

## 2026-11-28：修复动作 8 被 PID Burst 捕获门控误停

- 动作 8 使用普通 ULog43 时不再因 `ULog_PidBurstActive()==0` 被运行期捕获检查误判为故障；高频动作 0…7 的门控保持不变。
- 增加动作 8 连续主循环回归检查。网页构建、viewer、ULog 和 race 测试结果以本轮命令输出为准。

## 2026-12-01：工程同步前验证

- 用户要求同步当前工程到 GitHub；当前分支为 `refactor/architecture-v2`，远程为 `Wangdachang888/GongChuangSai`。
- 同步前验证 PASS：`tests/ulog/run.ps1`、`tests/race/run.ps1`、`node viewer/build.cjs`、`node viewer/test.cjs`、`git diff --check`。
- 本次提交包含工作区现有的调试固件、网页、视觉源码、测试和文档修改；未包含生成的 HEX/AXF/BIN 或外部日志文件。
- NOT_RUN：STM32/OpenMV 烧录、BT10 实时通信、视觉标定、机械动作和实车验收；主机测试不替代目标硬件验收。

## 2026-12-01：同步时合并远程测速修复

- 当前工程同步先创建本地快照提交；首次普通推送前检查发现远程分叉，因此获取远程后采用普通合并，保留双方历史，不强推、不变基。
- 两个长期文档的追加记录冲突已保留双方内容；控制源码自动合并，保留远程 AB 四边沿测速修复。
- 合并后网页控制器回归曾 FAIL：HAL 测试桩缺少 EXTI1_IRQn/EXTI3_IRQn。现仅补齐 viewer/test.cjs 测试桩定义，未更改硬件控制逻辑；完整网页回归重跑 PASS。
- 合并后 PASS：tests/ulog/run.ps1、tests/race/run.ps1、python tests/motor_mt/test_mt.py、完整 node viewer/test.cjs、git diff --check；改动文件密钥扫描未发现凭据。
- 本轮未重新执行 Keil 编译、烧录或实车测试，均为 NOT_RUN。同步最终结果以提交/推送命令及远程 SHA 核对为准。
## 2026-12-01：视觉启动无空闲应答的排查补丁

- 合入用户preview_fixed的三处兼容修正；给空闲预览snapshot增加一次异常退出预览的保护，避免普通取帧异常终止通信主循环。保留LCD同步SPI和get_pixel((x,y))修正。
- 增加OpenMV IDE的串口初始化/CANCEL接收/IDLE发送诊断；不周期广播READY、不延长或取消STM32真实空闲握手，不改硬件资源、控制器及比赛任务。
- 用户诊断为有效帧0/错帧0/无UART故障，实际根因尚需结合IDE输出和双向接线核对，不能声称本补丁已经修复用户实车通信。
- PASS：完整race主机回归（新增空闲预览异常后CANCEL/STATUS恢复）、Python语法、git diff --check。Keil SKIP（无固件修改）；真实OpenMV/USART3/网页恢复NOT_RUN。
