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

## 2026-11-29：圆环首次实测标定与方向预览

- 用户确认当前尚未实测标定。此信息只能确定缺少相机到车体位移映射，不能据此断言实际方向/步长问题已全部解决；零/无效矩阵仍仅允许观察，不猜测符号或更改 PID。
- 现有网页增加三点标定：A 初始，A→B 实测有符号车体 X 位移，B→C 实测有符号 Y 位移，不返回 A；厘米转换米后求 J 两列，支持从只观察的新鲜实车观测取圆心或手填 cx/cy。拒绝模拟/过期/错编号取点、变化不足 4 px、近奇异矩阵；无效输入保留旧矩阵。
- 新增按当前固件公式的微调方向/毫米步长预览，明确其为计算值。取点、计算、清空不发蓝牙运动命令，填入后下轮开始才通过原 RINGCAL 写 RAM。首次标定默认展开，继续要求实测和小步验证。
- 本轮只修改已有网页源码/测试/使用文档及生成 HTML；未修改固件、默认 PID、比赛或硬件分配，无需因此重新烧录。
- PASS：node viewer/build.cjs、node viewer/test.cjs 全套回归、node --check viewer/viewer.js、git diff --check。首次回归因测试 near 的误用出现 FAIL，修正断言调用后完整重跑 PASS；覆盖实测符号/厘米换算/连续两段差分、交叉耦合矩阵、退化拒绝、旧矩阵保留、过期/错编号/模拟阻挡和预览不发蓝牙。实车标定、方向、运动精度与浏览器实际布局 NOT_RUN；固件本轮未变，未重复编译。
- 同步 SYNC FAIL：标准提交脚本因本轮清单外的既存固件/测试等混改拒绝执行，未创建新提交或推送，HEAD 仍 dfbcc02；未扩大暂存范围或绕过脚本。origin 已核对正确，远程 SHA 查询因 github.com DNS 失败未确认。修改已保留本地网页。

## 2026-11-30：圆环识别—驱动时序和通信退出复查

- 真实 OpenMV 主循环回归复现 FAIL：STEP_DONE 后清空去重标记、下一帧跳过检测时，上一帧缓存坐标被作为新 step 上传。现保留去重标记，并要求检测时间严格晚于当前 STEP_DONE 接收时间；不改数字识别算法、标定矩阵或运动参数。
- OpenMV 严格序号门会拒绝 STM32 单独复位后的低序号 CANCEL，使相机准备一直超时。现仅对完整校验通过的单字段 CANCEL 重建接收序号边界，其他重复/倒序运动请求仍拒绝；不清空任务码/取料进度，不新增协议字段。
- 匹配目标的 LOST 清除当前位置及应用层独立观测副本的有效性，并重置稳定计数；同一批 POS 后跟 LOST 时拒绝使用已丢失样本发车。微调中只保留当前有限步，停稳后必须取得新观测才能再修正。错误目标 LOST 不使本轮观测失效。
- 活动圆环 RX/TX 故障在下一次主循环 Vision_Poll 经既有停车回调退出，不等微调到位；ISR 不驱动车辆。成功须当前 session 的 ACK,ARRIVED 后再收到 IDLE；单独 IDLE 不能冒充成功，收尾最多等 2.5 s。
- 识别首次观测预算由 2.5 s 分离为 10 s（数字至少 3 次 OCR 投票、检测隔帧）；后续新观测仍 2.5 s，ALIGN ACK 1.6 s，整体 35 s 和网页配置总时限继续生效，较短者优先。短时观察/跟踪若从未消费有效 POS，返回 RING_NO_OBSERVATION 故障，不能报告正常完成。
- 网页明确区分等 ACK、相机已接单正在识别、历史观测/微调、等待完成确认；本会话尚无有效 POS 时不画虚构圆心。ULog43 和现有 V4 报文格式不变；未改 PID、TIM6、UART 分配或比赛路线。
- PASS：GCC race/UART/ring、ULog/PID_Test 全套、实际 OpenMV 命令循环与实际 V4 解码器（摄像头/串口桩）、网页构建、JS 语法、完整网页回归、git diff --check。旧缓存回归曾 FAIL，修复后重跑 PASS。Keil PID_Test、GongChuangSai 依次全量构建，日志均为 0 Error(s) / 2 既有未使用变量 Warning(s)，HEX 已重生成；UV4 进程码 1 表示有警告，不以外层 PowerShell 返回码冒充无警告。实车识别帧率、曝光/机械延迟、校准方向、真实通信及运动 NOT_RUN。
- 配套更新需要 STM32 PID_Test.hex、OpenMV main.py 和 utils.py，以及新版 v4 HTML；没有自动烧录、启动相机或发车。
- 同步 SYNC FAIL：标准脚本因清单外 17 个既存混改文件拒绝暂存/提交；未绕过脚本、扩大提交范围或覆盖旧改动，本轮没有新提交，工作区保留修复。普通远程查询被沙箱拒绝后按规则提权查询成功，远程开发分支 SHA 为 `7b075ce0291d53d9600690b9b442d26b868dab55`；这只是远程查询结果，不代表本地修复已推送。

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

## 2026-11-28：数字圆环网页对齐与持续跟踪测试

- 用户已确认沿用现有黑色印刷数字圆环 1/2/3。PID 页面新增独立圆环卡片，支持只观察、对齐一次后停车、持续跟踪同一编号；显示圆心/目标/容差框、带纵轴刻度的 dx/dy 像素曲线、观测年龄、累计微调次数、状态和原因，可单独导出观测 CSV，模拟自测明确标记 SIMULATED。
- PID_Test 动作 9 复用 AppRingAlign/Vision/唯一 X/Y/TH 位置环；USART3 复用既有 UART 路由。普通 43 列底盘日志与圆环元数据同时归档，不启动 PID Burst，不改比赛任务、引脚、PID 或 TIM6 调度。比赛默认仍为单次圆环模式。
- 首次移动前必须实测二维像素矩阵（px/m）并输入网页；RAM 标定拒绝零/近奇异矩阵，X/Y Kp 必须非零。观察模式零 PWM、保持编码器更新；镜头高度/姿态改变须重新标定。测试不控制升降或机械臂。
- 默认微调限速 5 cm/s、最大单步 10 mm、容差 8 px、时限 30 s；可设 1～12 cm/s、1～50 mm、1～30 px、1～35 s。测试临时收紧位置容差至不超过 0.5 mm，结束恢复原值/限速；微调超时随步长和速度留出时间，视觉丢失/超时和既有 IMU/调度故障均停车。
- 网页开始逐条等待 RESET/标定/配置/STARTED；停止取消启动链，迟到 ACK 不再发 RUN。取消后的空闲相机 ACK,IDLE 可恢复，不必手动复位。圆环下一轮复用 RESET 已确认的 500 ms 真实停车观察，避免故障/取消后额外卡住；PID 写入门控保留。
- 验证 PASS：GCC 比赛与 PID_Test USART3 路由、圆环控制、ULog/PID_Test 全套回归（含真实 V4 报文、无 Burst、微调超时、观察零 PWM、连续复位/再启）、完整网页回归（ACK 串行/标定/停止迟到回复/导出/模拟）、网页构建和 git diff --check。实现过程曾因日志接口误用及测试断言/新轮门控出现 FAIL，已修复并重跑。
- Keil 全量重建 PID_Test、GongChuangSai 均 0 errors / 2 existing warnings（停车上传关闭路径两个未使用变量）；生成 PID_Test.hex。比赛 Map 未包含 AppPidTest 测试函数。实机烧录、镜头标定、微调方向/精度、丢目标停车及连续多轮 NOT_RUN；浏览器 file URL 视觉预览受工具协议策略限制未执行，不能把 Canvas/DOM 测试当作实机或实际布局验收。
- 使用顺序：烧录 PID_Test → OpenMV 现有数字黑环 V4 → BT10 直连 → 预热/停车 → 只观察核对 → 实测标定 → 选择编号与模式开始 → 观察终态/END → 停稳后再次开始。详见 viewer/README.md 圆环章节及硬件验收表。
- 同步：标准脚本 SYNC FAIL，因 Control/Motor.c、Control/Motor.h、Control/mecanum_chassis.c、tests/race/stubs/board.h、tools/bt10_ble_receiver.py 存在此前混合修改而拒绝；本轮未生成提交、未推送。远程 SHA 两次查询均因 github.com DNS 解析失败未确认，不宣称已同步。

## 2026-11-28：修复位置外环路线测试完整链路

- `ROUTECFG` 成功后固件和网页选择动作 8；运行期不再错误要求 PID Burst，启动前释放残留 Burst，恢复普通 ULog43。动作 0…7 的高频采集门控保留。
- 动作 8 清除旧速度测试留下的车体系标志，将启动姿态下的车体方向位移转换为世界目标。仅 PID_Test 使用合成速度限幅和低速路线限速，结束在临界区恢复原速度上限；比赛位置环行为不变。
- ULog43 列数保持 43；ch12/13 将世界目标速度转换为车体速度，使目标与实测速度坐标一致。位置仍是世界里程计坐标，不能替代打滑后的外部真实位置测量。
- 网页在 STARTED 后清空旧曲线/待绘帧、分开归档并恢复每轮 END 自动下载；区分到位、超时、取消、故障及终态缺失，支持读取状态补确认。停止回复采用真实终态，不伪称到位。
- 使用顺序：停稳 → 准备下一轮/READY → 读取或写入外环 → 应用路线/ROUTE_CONFIGURED → 开始/STARTED → 整车轨迹与波形 → END → 停稳后下一轮。不自动清零外环，无需复位 MCU。
- 主机测试桩补齐 STM32 HAL 和网页 DOM；曾因桩缺失出现 FAIL，修复后回归。新增八方向/非零航向、真实位置环合成限速、43列坐标、多轮完成/超时/复位、分轮归档与下载覆盖。
- 验证：`tests/ulog/run.ps1`、`tests/race/run.ps1`（GCC）、`node viewer/build.cjs`、完整 `node viewer/test.cjs`（含 STOP/状态补读、多轮归档与下载）、HTML 源码一致性和 `git diff --check` PASS。Keil `PID_Test`、`GongChuangSai` 均编译成功，0 errors / 2 warnings（已有的停车上传关闭路径变量未使用），已生成 PID_Test.hex。烧录、BT10 实车路线/连续多轮和位置精度为 NOT_RUN。
- 同步：标准脚本因工作区存在此前混合未提交修改拒绝提交；未把这些修改整体提交。远程 SHA 查询遇到 github.com DNS 解析失败，未确认远程同步。

## 2026-11-23：在线死区补偿范围扩展至 1000 与低速自转测试

- `@PID CONFIG` 和网页在线配置的速度环死区补偿范围扩展为 `0…1000`，与输出上限一致；使用接近 1000 的值时必须特别注意启动后超速。
- PID_Test 动作 6 新增原地左转/右转方向，方向编号 4/5 使用 `omega` 目标，前后/左右方向编号 0…3 保持不变。
- 比赛流程、TIM6 调度、普通动作编号和日志协议未改变；BT10 实车自转、最大死区边界和机械安全验证仍为 `NOT_RUN`。

## 2026-11-22：在线死区补偿范围扩展

- `@PID CONFIG` 和网页在线配置将速度环死区补偿合法范围从 `0…500` 扩展为 `0…800`（历史记录；当前范围已扩展至 1000）。
- 开环 PWM 死区扫描仍保持每级 20、最大 ±1000；扫描不依赖当前死区补偿值。
- 输出上限仍为 1000，使用 700…800 的死区时需确认剩余调节范围和实车低速响应。
## 2026-11-22：PID 强制停车复位调试会话

- 网页新增“强制停车并复位 PID 调试”：停止 PID_Test 和实时采集，等待停车安全门后发送 RESET，恢复到下一轮调试初始阶段。
- PID 输入始终可编辑；参数写入仍由固件原有的 500 ms 停车安全门最终检查。
- 未改变比赛流程、普通速度环和硬件调度；真实 BT10 停车与写入仍需实车验证。
## 2026-11-22：开环扫描停止安全门

- Motor_Stop() 清除诊断开环覆盖，动作 5 完成、取消、超时或故障后不会再由 1 ms 更新恢复最后一级 PWM。
- 普通速度环与比赛流程未改变；动作 5 仍需实车验证编码器方向、四轮运动和匀速判定。

# GongChuangSai 项目状态

## 2026-11-22：开环 PWM 梯形死区测量

- PID_Test 新增动作 5：0 输出 1 s 后，以 20 PWM 为步长逐级扫描 +20…+1000，回零 1 s，再扫描 -20…-1000，最后回零；每个平台保持 1 s。
- 动作 5 使用 PID_Test 专用开环输出覆盖，绕过速度目标斜坡、前馈、积分、kick 和 slew，日志中的 `output` 是实际请求的 PWM 控制量；每个轮子的编码器测速仍由现有 M/T 估计器完成。
- 网页死区测量保留整轮实时帧，按平台检测首个同向运动 PWM（起动阈值）和速度波动不超过 20% 的首个 PWM（匀速阈值），只提供建议，不自动写入死区补偿。
- 普通速度环、比赛流程、默认电机参数和 TIM6 调度未改变。动作 4 旧低速停滞诊断保留兼容；动作 5 的实车安全、编码器方向和 PWM 上限仍为 NOT_RUN。

## 2026-11-22：PID 调试默认关闭位置外环

- 网页 PID 调试页新增 X、Y、TH 三组位置外环的读取、逐组读回的一键写入和一键清零；沿用现有 `@PID GET/SET` 协议及停车 500 ms 安全门，不改变固件默认参数或比赛流程。
- “准备下一轮”默认勾选“准备内环测试时自动清零外环”。收到 `READY` 后，网页依次将 X/Y/TH 的 Kp、Ki、Kd 写为 0，并逐组读回确认；清零失败会明确提示，不会启动测试动作。
- 取消勾选后可手动填写并整组写入外环参数。当前固件实际有三个位置外环通道（X、Y、TH）；内环测速调试默认三组均关闭，位置环调试需主动取消自动清零并写入参数。
- 主机网页语法和构建已验证；BT10 实车外环读写、停车门控和内环测试仍为 NOT_RUN。

## 39. AB 四边沿 T 法低速测速修复（2026-11-22）

- `Control/Motor.c` 将 TIM2/TIM3/TIM4/TIM5 的编码器 A、B 两相均配置为 EXTI 双边沿时间戳；硬件 TI12 计数模式、方向定义和 `Motor_GetSpeed` 接口保持不变。
- T 法每个 AB 边沿按 1 个 TI12 有效计数换算，覆盖约 6 mm/s（约 95 ms/边沿）和 12 mm/s（约 48 ms/边沿）；默认无边沿超时由 120 ms 调整为 180 ms，超时立即清除速度滤波状态并判零。
- `Core/Src/stm32f4xx_it.c` 增加 PA0/PA1、PA15/PB3、PB4/PB5、PB6/PB7 的 EXTI 入口；未修改 PID、死区、Kick、比赛状态机、运动学或 PWM。
- 主机 M/T 合成测试 PASS；四轮 6/12 mm/s 的编码器连续性、烧录和实车停车判零仍为 NOT_RUN，需在 PID_TEST 独立测试动作中验收。



## 2026-11-22：修复 live-only PID_Test 结束帧与第二轮门控

- 正式 `ULOG_PID_PARKED_UPLOAD_ENABLE=0` 时，PID_Test 结束发送的是普通 `#BTLOG,END`；网页同时处理 `#BTLOG,END` 和兼容的 `#BTLOG,PID_END`，不会再因没有停车缓存统计而把实时流留在未完成状态。
- 网页将实时流结束和停车缓存上传完成拆开维护；RESET 收到 `READY` 后也释放上一轮残留门控，因此结束一轮后可按“准备下一轮 → 开始测试”进入下一轮。
- 生产 live-only 路径的结束标志是整车 `#BTLOG,END`；`#BTLOG,PID_END` 仅保留旧缓存兼容。手动 STOP 在动作仍运行时等待 STOPPED，应答后再释放网页门控。
- 只修改 viewer 状态处理和主机回归；比赛流程、TIM6、电机控制、USART3、默认 PID 与正式固件协议未修改。
- 主机 `node viewer/build.cjs`、`node viewer/test.cjs`、`tests/ulog/run.ps1 -Compiler D:\minGW\mingw64\bin\gcc.exe`、`tests/race/run.ps1 -Compiler D:\minGW\mingw64\bin\gcc.exe`、`git diff --check` PASS。Keil、烧录、BT10 实车连续轮次和机械安全验收仍为 `NOT_RUN`。

## 2026-11-22：修复 PID_Test 连续轮次握手与 UART 忙重试

- `TEST_RESET` 使用独立的停车安全门；终态、取消、超时或故障后会清理残留 PID Burst，并重新打开已经结束的日志会话，避免第二轮 `@PID START` 因日志永久停止或旧采集残留而卡在 `PID_ARMED`。
- UART2 的 `HAL_BUSY` 发送结果保留队列头尾并在后续主循环重试；`@PID START` 被拒绝时排队返回 `#BTLOG,PID_REJECTED,<reason>`，不再静默丢失握手结果。
- 网页修复 BLE 回复竞态、请求 ID 过滤、重复启动保护、迟到 `PID_ARMED` 清理；取消/超时会发送普通 `@PID STOP` 清理采集，停止动作同时结束测试状态。
- 新增主机二轮回归：`TEST_RESET → START → PID_ARMED → TEST` 完成一轮后再次 RESET/START；比赛流程、TIM6、电机默认 PID、USART3 和底盘调度未修改。
- 主机 `node viewer/build.cjs`、`node viewer/test.cjs`、`tests/ulog/run.ps1 -Compiler D:\minGW\mingw64\bin\gcc.exe`、`tests/race/run.ps1 -Compiler D:\minGW\mingw64\bin\gcc.exe`、`git diff --check` PASS。Keil 编译、烧录、BT10 实车连续轮次和机械安全验收仍为 `NOT_RUN`。


## 35. 四轮 M/T 混合测速（2026-11-22）

- `Control/Motor.c/.h` 保留 TIM2/TIM3/TIM4/TIM5 TI12 编码器接口，在各 CH1 引脚增加 EXTI 上升沿时间戳；ISR 只记录 DWT `CYCCNT`、方向和序号，测速换算仍在 `Motor_Update`。
- 低速采用 T 法、高速采用 M 法，默认进入/退出阈值为 5 ms 窗口绝对计数 `<=2` / `>=4`，无有效边沿或超过 120 ms 超时判零；异常时间戳回退当前 M 估计。阈值与超时可通过宏覆盖，尚未实车标定。
- `Encoder_ReadDelta` 按 TIM2/TIM5 32 位、TIM3/TIM4 16 位分别做有符号回绕差分；未改 PID、前馈、死区、输出限幅、运动学、比赛状态机或编码器方向。
- 新增 `tests/motor_mt/test_mt.py` 合成测试，覆盖正反向、16/32 位回绕、切换滞回、异常时间戳与停脉冲超时；结果 PASS 仅代表主机算法检查，实机 NOT_RUN。
- `tests/ulog/run.ps1` 固定其旧三档 PID 序列测试使用 `APP_PID_TEST_FREQUENCY=0`，并修正 PowerShell 预处理冲突检查的错误流处理，使现有 ULog 回归在当前频域默认配置下可执行。
- `tests/race/run.ps1` PASS；`tests/ulog/run.ps1` PASS；Keil ArmCC 5.06 Rebuild PASS（0 error/0 warning）。未烧录、未执行编码器边沿/低速实车验证。


## 2026-11-22：PID_TEST 回复可靠重试与网页超时

- 车辆对 PID_TEST 的控制回复不再使用一次性 best-effort 发送；USART2 队列拥堵时会保留回复并在主循环重试。
- 网页 RESET、STOP、STATUS 命令 2 秒未收到回复时明确报错，避免把通信故障显示成无限等待。
- 比赛流程、TIM6、电机控制、USART3 和默认 PID 未修改。主机回归 PASS；未烧录、BT10 实车验收 NOT_RUN。

## 2026-11-22：修复 PID_ARMED 握手在串口拥堵时丢失

- PID_Test 高频会话一旦启动，暂停同一 USART2 上的普通 43 列整车日志，仅发送 200 Hz PID 实时帧，避免 230400 波特率队列拥堵阻塞连续测试。
- `PID_ARMED` 由主循环重试发送，网页收到后才发送动作命令；有效启动请求不会因一次队列不足而永久卡在“等待 PID_ARMED”。
- 比赛 Target、TIM6 1 ms 电机更新、10 ms 底盘调度、原有比赛日志和 PID 参数均未修改。未烧录、未完成 BT10 实车连续轮次验收（NOT_RUN）。
- 主机 `tests/ulog/run.ps1` PASS，`git diff --check` PASS。

## 36. BT10 在线速度环控制配置（2026-11-22）

- 速度环支持通过 BT10 在停车安全门控下在线修改 `period_ms`（1…20 ms 整数窗口）、`integral_max`、`output_max`、`deadzone` 和 `ff_gain`；这些参数进入四个 `Motor_t` 的 RAM 运行时字段，复位恢复默认宏值。
- `@PID CONFIG` 是完整原子配置请求；网页先 GET 当前版本，再逐轮 CONFIG、GET 读回并做最终版本复核。旧 `@PID SET/GET` 与 PID_USED 字段格式保持兼容。位置环没有伪造同类配置能力。
- 周期只改变已有 1 ms 电机更新内的速度采样窗口，不改变 TIM6 中断频率、10 ms 底盘调度、UART 资源或比赛状态机；写入时清除速度累计窗口、kick 和输出历史，避免新旧周期混用。
- `tests/ulog/run.ps1`、`tests/race/run.ps1`、`node viewer/build.cjs`、`node viewer/test.cjs`、`git diff --check` PASS；UV4 命令返回 0。未烧录，BT10 实机写入、边界效果、失电恢复和比赛验收 NOT_RUN。

## 37. 死区测量与停车上传可视化（2026-11-22）

- PID 页面新增“在线测量四轮死区”，复用 PID_Test 动作 4 的低速正反向诊断；停车上传完成后按目标/实测同向且实测超过目标 5% 的首批样本估计每轮正、反向输出阈值。结果只填入网页现有单轮死区输入框，仍需人工确认后执行停车写入，不自动修改车辆。
- 停车上传增加进度条和文字状态：已收帧/应收帧、百分比、平均帧率、已用时间、预计剩余时间和完成状态；缺少 `PID_STATS` 或 `PID_END` 时明确显示未完成。
- 早期单缓存方案曾要求 `PID_END` 后再 `TEST_RESET`；该停车补传已由 D023 关闭，正式固件使用连续实时流归档，终态直接结束。显式兼容宏仍可单独回归旧缓存协议。主机网页回归 PASS，BT10 实机死区测量、写入和多轮验收 NOT_RUN。

## 38. 取消 PID_Test 停车自动上传（2026-11-22）

- 正式固件默认 `ULOG_PID_PARKED_UPLOAD_ENABLE=0`。动作运行期间保留 200 Hz BT10 实时流和网页本地归档；动作结束不再逐帧发送 20 秒停车缓存，避免 USART2 队列和 `ULog_Stop()` 等待导致下一轮卡住。
- `PID_Test` 仅在 RUNNING 状态检查实时采集门控；终态可直接执行 `TEST_RESET`，网页使用“下载完整实时 PID CSV”保存已接收数据。旧停车补传路径仍可由主机测试显式打开，用于协议回归。
- `node viewer/test.cjs`、`tests/ulog/run.ps1`、`tests/race/run.ps1`、`git diff --check` PASS；未烧录，BT10 连续多轮和实车验收 NOT_RUN。

## 35. BT10 网页一键 PID_Test 流程（2026-11-22）

- `PID_Test` 增加 BT10 主循环命令：`@PID TEST <id> <action>`、`TEST_STOP`、`TEST_RESET`、`TEST_STATUS`。
  UART 中断只排队，`AppRuntime` 在原有 IMU、停车、日志设防和故障门控下消费请求；比赛 Target 不响应这些动作。
- 内置动作编号：0 伯德图多正弦、1 三档阶跃、2 低速正反向、3 中高速阶跃、4 低速停滞诊断。复用同一 `AppPidTest` 状态机，不新增底盘/PID执行层。
- 测试进入终态后自动停止 PID Burst，继续走既有停车上传；`TEST_RESET` 在终态、零目标/零输出、低轮速且连续停车 500 ms 后重新装载，不复位 MCU、不改 PID、不自动写参数。
- 网页 PID 页新增动作选择、准备下一轮、开始、停止、状态按钮，并自动发送 `@PID START` 后再发送动作命令；收到 `PID_END` 后提示可开始下一轮。网页日志源仍为只读，必须直连 BT10。
- 主机验证：`tests/ulog/run.ps1`、`tests/race/run.ps1`、`node viewer/build.cjs`、`node viewer/test.cjs`、`git diff --check` PASS。Keil 编译、蓝牙实车启动/停止/多轮上传和机械安全验收 NOT_RUN。


## 34. 频域测试动作（2026-11-22）

- `AppPidTest` 增加编译期开关 `APP_PID_TEST_FREQUENCY=1`，PID_Test 默认开启且与低速 creep
  互斥；比赛 Target 仍为 `APP_PID_TEST_ENABLE=0`。动作是 4 s 零速预热、40.96 s 正向固定工作点多正弦、2 s 停稳；基准 0.030 m/s，
  每个分量 0.002 m/s，频率与网页 5 ms/1024 点窗口对齐，目标不跨零，名义位移约 1.35 m。
- 仅 PID_Test Target 使用该宏；比赛 Target 必须保持 0。反向须独立编译/独立文件，不能拼接。
  仍由原物理按键、采集设防、故障停止和停车写参门控管理；不自动写参数、不改变比赛流程。
- 关联说明已写入 `viewer/README.md`。本次修改未烧录、未执行实车动作；Keil 和真实 200 Hz
  上传为 NOT_RUN，需人工确认四轮反馈正常、无持续饱和/停滞后再采集。

## 33. 伯德图与独立频域初选（2026-11-21）

- 在现有PID页加入输出→轮速幅值、相位、相干性图及参考互谱比辨识，不依赖一阶模型通过。
  连续200Hz、唯一参数快照、外生目标来源确认、两半独立频谱一致性和局部线性工况门控。
- PI相位整形/P-I有界搜索，保留Kd；真实离散控制器、±20%参数边界、带内相位余量/敏感度
  与两半频响压力检查，支持人工填入原停车写入区。没有自动写车、开车或固件参数变化。
  原时域/AI门控不变。详细边界与采集方法见viewer/README.md和DECISIONS D019。
- PASS：已知独立离散电机闭环多正弦数据恢复幅值/相位/3帧延迟；非一阶拟合路径产生有界初选；
  常值/缺口/100Hz拒绝、噪声降低相干性、两半动力学变化、频带不足拒绝、目标来源确认和换文件复位。
- 只读11512帧实车文件复核：四轮可靠频点均0，零速/slew/大幅调制显著；RR饱和约41%。
  频域路径同样不给该日志伪造PID。此测试不能证明当前实车已整定。
- PASS：网页构建、完整viewer主机回归（含真实Motor.c一致性/四轮写参/AI/归档）、JS语法和
  git diff --check。无正式文件新增/删除/移动；无关工作区文件SHA256与修改前一致。
- Keil NOT_RUN（本次仅网页改动，无固件编译需求）；真实扫频/多正弦采集、新参数效果、现场浏览器
  视觉验收、真实蓝牙写参/DeepSeek请求NOT_RUN。未烧录、未启动运动，原无关工作区改动保留。

## 1. 项目目标

本项目目标是为 STM32F407/C30D 主控的小车提供可维护的比赛固件，保留四轮麦克纳姆底盘、编码器里程计、ICM20948 姿态、OpenMV 视觉通信、二维码路线、数字圆环微调、夹取机构和 D36/步进调试能力。正式工程是 `MDK-ARM/GongChuangSai.uvprojx`，历史工程和实验包只用于追溯。

电脑端验收通过只表示协议、状态机和静态结构具备可测试性。Keil 编译、下载、OpenMV 通信、底盘运动和机械动作仍必须在目标设备上单独验收。

## 2. 当前 Git 与工具链

- 当前开发分支：`refactor/architecture-v2`
- 重构前稳定基线：`79de1dd`
- 当前工作区状态：以 `git status --short` 的实时结果为准。
- 目标工程：`MDK-ARM/GongChuangSai.uvprojx`
- 配置目录：`Config/`，包含 `app_mode.h` 和 `race_config.h`。
- 主机测试编译器：`D:\minGW\mingw64\bin\gcc.exe`
- 已发现主机测试：`tests/race/run.ps1`、`tests/ulog/run.ps1`
- 已定位 Keil/Arm 工具链：`D:\keil\UV4\UV4.exe`、`D:\keil\ARM\ARMCC\Bin\armcc.exe`、`D:\keil\ARM\ARMCC\Bin\armlink.exe`；注册表 MDK 产品版本为 `V5.24a`，实际 uVision 构建日志使用 MDK-ARM Plus `V5.37.0.0` 工具链组件。
- 不自动合并 `main`、不烧录；经授权的普通推送只允许当前开发分支，并按 `AGENTS.md` 的规则完成。

## 版本同步状态

- GitHub 远程：`git@github.com:Wangdachang888/GongChuangSai.git`。
- 授权自动推送分支：`refactor/architecture-v2`。
- 本次自动同步机制启用前最后确认：本地和远程开发分支均为 `4f26e96699d1ba9abd4419461ee924993a5a24c2`，状态为 `SYNC PASS`。
- 自动同步脚本首次真实成功提交并推送后确认：提交 `673abab4f2da835267a08b126a917e791cae741b` 的本地和远程 SHA 一致，状态为 `SYNC PASS`。
- 自动同步脚本输出修复提交 `a00371d5e52ff935dfbb86bae18da2566149049f` 已完成普通推送；其本地和远程 SHA 一致，状态为 `SYNC PASS`。
- 当前未推送提交和远程 SHA：必须通过 `git rev-parse HEAD`、`git ls-remote origin refs/heads/refactor/architecture-v2` 动态查询，不在本状态快照中固定当前提交自身的 SHA。
- 自动同步脚本：`tools/commit_and_push.ps1`；它只接受明确文件列表，不会默认暂存整个工作区。
- 当前已知同步异常：无；若推送失败，必须保留本地提交并记录 `SYNC FAIL`，不得强制推送。
- 最近完成阶段：长期维护规则、架构文档、硬件验收记录、工程引用清理、GitHub 开发分支首次同步和自动同步脚本成功验证。

## 3. 硬件与引脚事实

- 主控：STM32F407，底盘板为 C30D 资源布局。
- 四轮电机使用 TIM1/TIM9/TIM10/TIM11 PWM 和 TIM2/TIM3/TIM4/TIM5 编码器，具体方向、轮径、轮距和 PID 以 `App/app_runtime.c` 为准。
- IMU 使用现有 ICM20948 驱动和应用层姿态解算；比赛运行要求 IMU 初始化和数据持续有效。
- USART3 的 PD8/PD9 用于 OpenMV/视觉协议；非比赛模式可以接入 D36 文本调试命令。
- PB14/PB15 是 TIM12 舵机通道；PC7 是 `SERVO3` 转盘舵机输出。
- 升降步进使用 TIM8_CH1 的 PC6 脉冲，PC8/PC9 是方向输出；TIM8 的周期和通道配置由 `GongChuangSai.ioc` 与 `tim.c` 共同约束。
- 真实限位、零位、驱动细分、负载、电源和机械干涉情况没有由当前电脑测试证明。

## 4. 当前软件架构

启动入口在 `Core/Src/main.c`：HAL、GPIO、定时器和 USART3 初始化后调用 `AppRuntime_Init()`，随后启动 TIM6 中断并在主循环调用 `AppRuntime_Poll()`。唯一的 TIM6 周期回调也在该文件中。

`Config/` 负责运行模式和比赛参数；`Control/Motor.c` 负责轮毂电机速度环，`Control/mecanum_chassis.c` 负责底盘运动学、里程计和位置 PID，`Control/nav.c` 负责导航辅助；`App/app_runtime.c` 负责模式选择、设备初始化和实时桥接；`App/app_race.c` 负责比赛协调、按键、视觉、路线、圆环和夹取任务之间的互斥；`Hardware/vision.c` 负责协议、帧缓存和视觉结果；`App/app_ring_align.c` 负责圆环标定换算和闭环移动；`App/app_pick_fsm.c` 负责舵机、升降步进和夹取流程。

USART3 的 HAL 回调唯一入口是 `Hardware/bsp_uart_router.c`。比赛模式转给 `vision.c`，其他模式按配置转给 D36 命令模块。UART 中断不执行阻塞发送、底盘控制或机械动作。

## 5. 功能状态

| 功能 | 当前状态 | 证据或限制 |
| --- | --- | --- |
| HAL 启动与 TIM6 调度 | 已检查 | 主机静态检查；实机未运行 |
| 四轮电机、编码器、里程计 | 保留 | 参数未改；实机未验收 |
| IMU 初始化、偏置和航向反馈 | 保留 | 比赛状态机会检查有效性；实机零漂未验证 |
| 二维码路线与启停区 | 主机通过 | `tests/race`；OpenMV 实机未验收 |
| OpenMV V4、旧 `#SEQ`、二维码协议 | 主机通过 | `tests/race` 协议覆盖 |
| 数字 1/2/3 圆环接口 | 安全门已保留 | 当前四个圆环标定矩阵参数全为零，自动移动被禁止 |
| 圆环位置微调与握手 | 主机通过 | 真实相机、标定方向和停稳未验收 |
| 夹取状态机 | 代码保留 | 机械动作、舵机方向、升降步数未实机验收 |
| PC7 转盘舵机 | 代码保留 | 目标硬件动作未验收 |
| D36/步进调试模式 | 代码保留 | 需与比赛模式资源隔离，实机未验收 |
| ULog | 主机测试通过 | SD 卡路径、容量和持续写入未实机验收 |
| PID Burst 接收与网页分析 | 主机测试通过 | 独立 PID CSV、四轮指标和有边界候选已实现；固件高频缓存、BT10 吞吐和实车上传仍未验证 |
| 本地 AI 辅助调参 | 主机测试通过 | 基于指标的可解释候选排序、前馈偏置诊断和置信度已实现；不是云端模型，不自动写入车辆 |
| DeepSeek 本地代理 | 主机测试通过 | `tools/deepseek_pid_proxy.py` 只绑定本机、从环境变量读取密钥；API 调用和实车参数写入仍需人工验证 |

## 6. 当前默认配置

- `APP_RUN_MODE` 默认是 `APP_MODE_RACE`。
- `RACE_PICK_ENABLE` 为启用状态。
- `RACE_PICK_DIRECT_KEY_TEST` 当前为 `0`，正式比赛短按进入二维码路线；机械夹取测试仅通过测试构建配置显式开启。这不等于完整比赛任务链已经实机接通。
- `RACE_PICK_TURNTABLE_ENABLE` 为启用状态，PC7 作为转盘舵机使用。
- 圆环 `J00/J01/J10/J11` 当前全为 `0.0f`，因此未完成标定前不会发出圆环底盘移动目标。

## 7. 最近工作

近期重构将视觉协议与圆环运动控制拆开，新增 `App/app_ring_align.c/.h`，保留 V4、旧 `#SEQ`、二维码和 OpenMV 兼容入口；同时保留底盘 PID、IMU、TIM6、步进、舵机、夹取和日志能力。历史实验资料已移入归档目录，主工程引用经过检查。

本轮长期维护工作新增根目录规则文件和长期状态文档，并已从 Keil 工程文件组移除仅含注释的 `main_example.c` 引用；历史文件本身仍保留。当前阶段将运行配置物理迁移到 `Config/`，不改变配置参数。

## 8. 当前任务与风险

当前任务是保持工程长期可交接、可回滚、可自动验收，并继续发现架构冲突。主要风险如下：

1. Keil/Arm 固件构建已可在当前环境执行，但构建通过不等于烧录和实机验收通过。
2. 圆环标定参数仍未测量，自动圆环流程安全禁止。
3. 机械动作均是开环步数/舵机角度，限位和实物误差没有软件闭环保证。
4. `app_runtime.c` 和 `app_race.c` 仍包含较多协调职责，后续拆分必须保持单一底盘控制权。
5. `Hardware/main_example.c` 是仅含注释的历史示例，已不再参与 Keil 构建；如果未来要删除历史文件，必须先确认归档可恢复。
6. 视觉和 D36 共用 USART3 资源，必须按编译模式保持唯一接收回调和唯一协议消费者。

## 9. 下一步优先级

1. 重新执行工程文件、回调、公开接口和阻塞路径静态检查。
2. 继续执行 Keil 命令行编译链接，并保存体积数据。
3. 测量并填写圆环像素到米制的标定矩阵，再进行低速实机验证。
4. 在断电检查和人工急停条件下逐项验证夹取、升降、转盘和底盘联动。
5. 完成 OpenMV、USART3、SD 卡日志和机械负载测试后再考虑合并稳定分支。

## 10. 测试与构建状态

- `tests/race/run.ps1`：`PASS`，覆盖路线、协议、圆环握手和比赛应用状态机。
- `tests/ulog/run.ps1`：`PASS`，覆盖正常、取消、超时、发送错误、格式错误、非有限值、手动和空指针场景。
- GCC `-std=c99 -Wall -Wextra -Werror`：随上述脚本通过。
- Keil/Arm 固件编译：`PASS`，ArmCC V5.06 update 5 (build 528)，`0 Error(s), 0 Warning(s)`。
- 真实烧录、OpenMV、底盘、圆环、夹取、舵机、步进和 SD 卡：`NOT_RUN`。
- PID Burst 网页解析/指标/候选、BT10 接收器语法与临时保存测试：`PASS`；STM32 高频缓存发送接口、230400 BT10 吞吐和停车后分批上传：`NOT_RUN`。
- 本地 AI 辅助候选排序、前馈低速回归诊断和安全边界测试：`PASS`；真实参数试验、回滚和实车闭环效果：`NOT_RUN`。
- DeepSeek 代理语法、无密钥拒绝和网页调用接口检查：`PASS`；真实 API 调用：`NOT_RUN`。
- 网页代理地址、`/health` 连接检查和按钮门控：`PASS`；浏览器自动启动本地 Python 进程：不支持，仍需手动启动代理。
- 本地一键启动脚本语法检查：`PASS`；实际双击启动和浏览器关联：`NOT_RUN`。
- 启动脚本读取用户级密钥、Python 命令选择和健康重试：`PASS`；实际 DeepSeek 网络调用：`NOT_RUN`。
- 启动脚本现改为运行时隐藏输入临时密钥，不写用户环境变量或配置文件；成功/失败会显示明确提示，并检查 Python、端口和 `/health`。重复启动时会复用已通过健康检查的 8787 代理。双击脚本的失败路径会等待用户确认；实际双击和真实 API 调用仍为 `NOT_RUN`。

## 11. 给下一位 AI 的交接

先读取 `AGENTS.md`、本文件、`docs/ARCHITECTURE.md` 和 `docs/DECISIONS.md`，再执行 Git 状态检查。修改前不要改变已验证的硬件参数，不要在 UART 或 TIM6 中断里增加阻塞逻辑，不要创建第二个底盘 PID 或第二个 UART 回调。完成每个独立修改后运行相关测试、执行 `git diff --check`、更新长期文档并在当前开发分支提交。所有涉及真实机械和视觉的结论都必须注明尚未实机验证。

## 12. Config 迁移最终验收（2026-11-17）

- `tests/race/run.ps1`：`PASS`。覆盖路线、位姿变换、停留/速度、取消锁存、时间回绕、故障、严格协议、流恢复、UART 扫描门控、旧帧处理、复位命令、IRQ 保留、溢出/错误/设防失败、环形 ACK/会话、重复步拒绝、标定移动、稳定 `STEP_DONE`、`ARRIVED/IDLE` 和比赛状态机。
- `tests/ulog/run.ps1`：`PASS`。覆盖正常、取消、超时、发送错误、格式错误、非有限值、手动和空指针日志场景，以及流程完成、启动复位和取消路径。
- Keil 工程静态检查：`PASS`。`MDK-ARM/GongChuangSai.uvprojx` 包含 76 个文件引用，全部路径存在且无重复；`IncludePath` 包含 `../Config`；Keil 工程引用 `Config/app_mode.h` 和 `Config/race_config.h`，不再引用旧的 `Hardware/` 配置路径。
- Config 迁移阶段：`COMPLETE`。本次仅完成最终验证和验收记录，没有开始 Control、BSP、Services 或 App 的下一阶段迁移。
- Keil/Arm 固件编译：`PASS`，当前已定位并使用 UV4 与 ArmCC；本次 Config 验收未修改业务代码。
- 烧录、OpenMV 通信、底盘、圆环、夹取、舵机、步进和 SD 卡：`NOT_RUN`。

## 13. Keil 编译与自动测试验收（2026-11-17）

- 工程：`MDK-ARM/GongChuangSai.uvprojx`。
- 编译命令：`D:\keil\UV4\UV4.exe -b MDK-ARM\GongChuangSai.uvprojx -j0 -o <build-log>`。
- 编译结果：`PASS`；使用 ArmCC V5.06 update 5 (build 528)，生成 AXF 和 HEX，`0 Error(s), 0 Warning(s)`。
- 程序尺寸：`Code=54004`、`RO-data=8664`、`RW-data=356`、`ZI-data=9540`。
- `tests/race/run.ps1`：`PASS`。
- `tests/ulog/run.ps1`：`PASS`。
- 本轮没有修改业务代码、PID、硬件参数、引脚映射或控制算法；没有执行烧录和硬件在线调试。

## 14. Control 阶段迁移进度

- `Motor.c/h` 已使用 `git mv` 从 `Hardware/` 迁移到 `Control/`。
- Keil 工程已改为引用 `Control/Motor.c/h`，并将 `../Control` 加入 IncludePath；主机测试脚本同步加入 `-IControl`。
- 本单元保留全部函数接口、PID 实现、轮毂电机参数和 TIM6 调度，不修改控制算法。
- `mecanum_chassis.c/h` 已使用 `git mv` 从 `Hardware/` 迁移到 `Control/`。
- `nav.c/h` 已使用 `git mv` 从 `Hardware/` 迁移到 `Control/`；Control 阶段的三个指定模块物理迁移完成。
- Control 阶段：`COMPLETE`。本阶段仅迁移 `Motor.c/h`、`mecanum_chassis.c/h`、`nav.c/h`，未开始 BSP 阶段。

## 15. Control 反向依赖解除（2026-11-17）

- `Control/nav.c` 不再包含 `app_imu.h`，`Nav_Update()` 改为接收 `NavImuSnapshot_t`；`Control/mecanum_chassis.c` 通过 `MecanumChassis_SetImuSnapshot()` 使用应用层注入的姿态快照。
- `Control/mecanum_chassis.c/h` 不再包含 `bsp_oled.h`，原有编码器和电机速度调试显示移至 `App/display_nav.c/h`。
- `App/app_runtime.c` 在 IMU 初始化和轮询后更新快照；航向零偏重置由 `App/app_square.c`、`App/display_nav.c` 发起，保留原有复位行为。
- `tests/race/run.ps1`：`PASS`；`tests/ulog/run.ps1`：`PASS`；`git diff --check`：`PASS`。
- 本批使用 `D:\keil\UV4\UV4.exe -b MDK-ARM\GongChuangSai.uvprojx -j0` 完整编译：`PASS`；ArmCC V5.06 update 5 (build 528)，`0 Error(s), 0 Warning(s)`，生成 AXF/HEX。未执行烧录和实机验收。

## 16. Hardware 职责整理与依赖优化（2026-11-18）

- `Hardware/bsp_ulog.c` 改为接收 `ULogAppSnapshot`，由 `App/app_runtime.c` 组装比赛、方形任务和 IMU 快照；日志公共轮询接口、43 通道含义和停止语义保持不变。
- `Hardware/vision.c/.h` 移除对 `App/race_fsm.h` 的依赖；二维码任务码校验保留在视觉协议模块内部，`RACE_TASK_CODE_SIZE` 兼容别名保留，OpenMV/V4、旧 `#SEQ` 和圆环协议未改变。
- `Hardware/bsp_d36_cmd.c` 改为通过 `D36CmdStepperOps` 回调表访问步进业务；文本命令、回复格式、USART3 和阻塞发送行为保持不变。步进配置宏移至 `Config/stepper_config.h`，消除 `Hardware/app_stepper_drive.c` 对 App 头文件的配置依赖。
- `Hardware/bsp_uart_router.c` 未修改，仍是正式工程唯一 HAL UART 回调入口；`app_imu.c/.h` 的自包含驱动依赖保留。
- `MDK-ARM/GongChuangSai.uvprojx` 已加入 `Config/stepper_config.h`，IncludePath 继续包含 `../Config`。
- `tests/race/run.ps1`：`PASS`；`tests/ulog/run.ps1`：`PASS`，包含比赛/非比赛模式、禁用日志和流程场景。
- Keil UV4/ArmCC 完整构建：`PASS`，ArmCC V5.06 update 5，`0 Error(s), 0 Warning(s)`；程序尺寸 `Code=54276`、`RO-data=8660`、`RW-data=356`、`ZI-data=9564`。
- 工程路径、重复引用、Hardware→App 依赖和 UART 回调唯一性静态检查：`PASS`；未改变 STM32F407、USART、TIM6/TIM8、GPIO、PWM、编码器、控制参数或协议文本。
- 实机烧录、OpenMV、D36、IMU、底盘、机械动作和 SD 卡持续写入：`NOT_RUN`。Vision 内部保留一份纯任务码校验逻辑，后续可在不引入层间依赖的前提下统一协议校验实现。

## 17. 网页调试台迁移衔接（2026-11-18）

- 新增 `docs/AI_HANDOFF.md`，记录网页调试台的文件清单、离线构建方式、轨迹/波形/回放能力、当前 ULog43 通道和迁移核对步骤。
- 网页源码位于 `viewer/`；通过 `node viewer/build.cjs` 生成根目录的 `kart_log_view_mecanum_v3.html` 和 `kart_log_view_mecanum_v4.html`。
- 网页按四轮编码器重建 `vx`、`vy` 和角速度，四轮轨迹由车体位姿和轮心偏移计算；这些结果是编码器运动学估计，不等于对地真实速度。
- 当前网页和主机测试不改变固件硬件参数，也不能替代 Keil 构建、烧录、OpenMV、底盘或机械实机验收；相关实机项目继续为 `NOT_RUN`。

## 18. OpenMV 边走边扫二维码（2026-11-18）

- `App/race_fsm.c/.h` 将二维码启动标志附着到搜索路段的 `MOVE` 动作；底盘仍执行原有里程计目标和到位保持，扫描不再占用独立停车状态。
- `App/app_race.c` 在动作进入时只调用一次 `RaceVision_BeginScan()`，主循环持续调用 `RaceVision_Poll()`；二维码成功后由现有 `Race_SubmitQr()` 校验、保存并只生成一次任务计划。
- `Hardware/vision.c/.h` 实现 `RaceVision_ScanFailed()`，将 ACK 超时、OpenMV `TIMEOUT` 和协议错误传递给 App；App 进入明确扫码/链路故障并走安全停止路径。UART 中断仍只接收和排队字节。
- OpenMV `vision_openmv_stm32_v4_redownload/OpenMV/main.py` 的 `QR` 任务在主循环连续调用 `find_qrcodes()`，连续确认三帧后发送 `QR`、`DONE,QR` 和 `IDLE`；本批未修改 OpenMV 工程。
- `tests/race/run.ps1`、`tests/ulog/run.ps1`：`PASS`；Keil UV4/ArmCC 完整构建：`PASS`，0 Error、0 Warning。二维码板搜索段的起点、终点、行驶方向、摄像头安装角和覆盖速度仍为 `NEED_CONFIRMATION`；OpenMV 通信、底盘运动和机械流程实机验证为 `NOT_RUN`。

## 19. BT10 BLE 日志链路（2026-11-19）

- 固件 USART2 继续使用 PD5/PD6、115200 8N1；发送改为中断发送队列，USART3 视觉链路保持不变。
- 日志结束时追加 `#BTLOG,END`，Windows 接收端收到后执行 flush/fsync/close；运行中不允许通过主机命令修改参数。
- 新增 `tools/bt10_ble_receiver.py` 和使用说明，连接 BT10 BLE GATT FFE0/FFE1/FFE2，保存 CSV，可选广播到本机 WebSocket `127.0.0.1:8765`。
- `viewer/` 增加可选实时 WebSocket 入口，继续使用现有 ULog43 解析和 vx/vy、位移、轨迹曲线。
- `tests/ulog/run.ps1`：`PASS`；`tests/race/run.ps1`：`PASS`；网页 Node 测试：`PASS`；Python 语法/帮助检查：`PASS`；真实 BT10 BLE、Windows GATT 和网页 WebSocket 联调：`NOT_RUN`。
- 未修改电机参数、PID 数值、USART3、TIM6 调度和机械控制；未执行烧录与实机验收。

### 能力与兼容性边界

- 当前仍输出原有 ULog43 数值行，因此已有 43 列 CSV 的 `vx`、`vy`、目标速度、航向、x/y、累计位移、轮速、电压和网页分析能力继续兼容；旧 ULog26 只能通过已有转换流程导入，补零字段不能当作实测值。
- BT10 负责无线传输，网页直接连接时把数据实时显示并写入浏览器 IndexedDB 日志仓库；Windows Python 接收器还可以把同一数据持续写入电脑硬盘 CSV。浏览器仓库属于当前浏览器/电脑，不能替代车辆端介质。
- TF 卡是车辆端离线介质，车辆断开电脑或蓝牙仍可保留文件；BT10 本身不提供车辆端持久化，BLE 断链、电脑休眠、浏览器关闭或接收端异常都可能造成未保存数据。接收器会在断链时尽量 flush 已收到内容，但不能恢复断链期间的数据。
- `#BTLOG,END` 是 BT10 接收端的结束标记，用于关闭电脑文件和结束网页会话；它不是旧 TF 卡文件系统的关闭命令。固件停止 USART2 日志后，TF 卡记录器若仍存在，仍需按其原有协议单独确认文件已关闭。
- 旧的 BT10/WHEELTEC APP 控制帧、USART3 视觉协议和 ULog43 日志格式是三套不同协议。当前实现兼容的是 ULog43 数据内容和 USART2 115200 8N1 传输路径，不承诺把旧 APP 控制命令自动解释为日志行；`@GET/@SET` 仅是当前电脑接收器的调试命令，运行中禁止 `@SET`。
- 当前真实 BT10 长时间传输、BLE 断链重连、整车结束时序和比赛环境可靠性仍为 `NOT_RUN`，需要实车人工验收。

## 20. 双启停区二维码扫描流程（2026-11-20）

- `Race_StartQrRoute()` 使用赛前锁定的人工启停区选择，保持两区车头 `Yaw=0°`，先沿 Y 正方向平移 140 mm，再将绝对场地 X 坐标转换为相对里程计位移。区 1 按 1400→1000→1400 mm 扫描并回到公共点，区 2 按 1000→1400 mm 扫描；两条路线最终汇合到 `(1400,290,0°)`。
- 扫描动作是普通 MOVE 的 `scan_start` 标记，速度限制为 100 mm/s；二维码接收继续在主循环异步完成。二维码校验并保存后由 `RaceVision_AckQr()` 发送 `ACK,QR,<session>`，当前扫描段仍完整执行，不会因提前成功跳过返程。
- OpenMV QR 任务取消固定识别超时，保留同一任务会话并限频重发待确认二维码；只有收到匹配确认后才发送 `DONE,QR` 并进入 `IDLE`。
- 不再按扫码次数推断启停区，不再执行扫码失败后的 180°旋转或反向补扫；二维码无效或扫描段结束仍未确认时进入故障并安全停止。`RACE_QR_FIELD_FRAME_CONFIRMED` 默认关闭，未完成场地原点、航向和路点实测前，App 拒绝启动绝对坐标路线。

## 22. 内环 PID 高频日志采样（2026-11-20）

- `Hardware/bsp_ulog.c/.h` 增加独立 PID Burst 环形缓冲接口，快照包含 1 ms 电机内环的四轮目标速度、实际速度和控制输出。
- TIM6 中断路径只复制固定大小标量到 256 帧 RAM 环，不执行格式化、浮点计算或 UART 发送；主循环通过现有 USART2 非阻塞队列逐帧发送 `#BTLOG,PID`，结束时发送 `#BTLOG,PID_END`。
- `ULOG_PID_BURST_ENABLE` 默认关闭，比赛构建不会自动占用 RAM、串口带宽或改变控制行为；仅在明确的诊断构建/测试流程中调用 `ULog_PidBurstStart/Stop`。
- 环形缓冲满时丢弃新样本并递增 `g_ulog_pid_burst_overrun`，不会阻塞 1 ms 电机更新。256 帧约覆盖 256 ms，不能表示无限长过程；长时间测试需分段或停车后分批上传。
- 主机编译、ULog 测试、Keil 完整构建和 `git diff --check` 已执行；BT10 实际吞吐、启停命令接入、停车后完整上传和实车内环效果仍为 `NOT_RUN`。
- `tests/race/run.ps1`、`tests/ulog/run.ps1`：`PASS`；UV4/ArmCC 完整构建：`PASS`，0 Error、0 Warning；OpenMV Python 语法检查：`PASS`；OpenMV、场地路点、旋转空间、摄像头和整车动作：`NOT_RUN`/`NEED_CONFIRMATION`。

## 21. 二维码后的原料区导航与视觉对准（2026-11-20）

- `App/app_race.c/.h` 增加了受配置门控的非阻塞流程：二维码路线完成并在公共汇合点停稳后，依次前往 `(2.100,0.290,0°)`、原地逆时针转 `90°`、前往 `(2.100,1.100,90°)`，再进入相机准备、JOB40 圆盘确认/微调和 JOB41 固定抓取位对齐；本阶段结束只报告 `APP_MATERIAL_ALIGN_COMPLETE`，不会启动 `PickFsm`。
- `Hardware/vision.c/.h` 增加 `AREA_OK,cx,cy,r` 和 `ARRIVED,MATERIAL,0,dx,dy` 的现有协议解析、结果/新鲜度访问接口；UART 中断仍只接收和排队，业务动作由主循环执行。
- `Config/race_config.h` 增加相机步数、俯仰、圆盘/抓取位标定矩阵和修正上限配置。`RACE_MATERIAL_ALIGN_ENABLE`、`RACE_CAMERA_CALIBRATED`、`RACE_GRIP_TARGET_CALIBRATED` 默认关闭/未标定；缺少真实标定时流程会安全故障，不会猜测步数或像素换算。
- `tests/race/run.ps1`：`PASS`（新增 AREA/ARRIVED 协议事件覆盖）；`tests/ulog/run.ps1`：`PASS`；OpenMV `py_compile`：`PASS`；Keil UV4/ArmCC 完整构建：`PASS`，0 Error、0 Warning；`git diff --check`：`PASS`。
- 相机安装高度/俯仰映射、圆盘和固定抓取位矩阵、夹爪标定、旋转包络、实际路线和整车动作：`NEED_CONFIRMATION`/`NOT_RUN`。

## 22. 比赛任务函数式架构规范同步（2026-11-20）

- 新增 `docs/RACE_ARCHITECTURE_RULES.md`，作为未来比赛业务函数式组织的唯一详细规范源，参考 GongXun2025 的任务函数顺序，但不复制其阻塞式执行方式。
- 更新 `AGENTS.md`、`docs/ARCHITECTURE.md` 和 `docs/DECISIONS.md`：后续比赛开发必须阅读该规范；`AppRace`、`RaceFsm`、`RaceTaskPlan`、`PickFsm`、Vision 和 Control 的职责边界以及单一底盘控制权保持明确。
- 本次仅同步文档和协作规则，未修改任何 `.c`、`.h`、CubeMX、Keil、驱动、标定、配置数值或运行行为；不代表当前比赛源码已经完成目标函数式整理。
- 文档链接和 `git diff --check`：待本轮执行；主机测试、Keil 编译和实机验证：`NOT_RUN`（本轮为文档-only）。


## 23. PID 20 秒记录与 200 Hz 实时链路（2026-11-20）

本节替代第 22 节的 256 帧试验实现。现已实现独立的 2000 帧定点 RAM 记录区，
以 100 Hz 保存 20 秒、200 Hz 最新快照实时发送、停车后上传；固件和网页协议已联通主机测试。
计时从显式开始采集起，包含等待运动时间；满 2000 帧自动冻结，提前停止保存已有数据。
20 秒缓存不是 20 秒 1 kHz 原始数据；1 ms 是 TIM6 调用周期，现有 Motor 速度 PID
实际每 5 ms 更新。未更改 Motor.c、PID 数值、前馈、底盘 10 ms 环或 USART3 资源。

- USART2 改为 230400 8N1，与用户确定的 BT10 配置匹配；USART2 IRQ 为优先级 5，
  低于 TIM6 的 4。旧 115200 串口接收端必须同步配置，普通 ULog43 字段和 20 Hz 不变。
- PID 功能编译启用但运行时默认未采集，开机不会自动采集或驱动车辆；
  ULOG_PID_BURST_ENABLE=0 可回收 56 KB 缓存。显式 @PID START 仅在停车且预热后接受；
  @PID STOP 只停止采集，不控制停车，不写 PID。
- ISR 内固定周期量化并复制标量，100 Hz 保存到 56000 字节记录区；200 Hz 实时包每帧36字节。
  主循环处理有界命令、CRC、组帧和发送。TX 队列预留 1024 字节给整车日志，
  饱和时丢实时帧并计数，停车上传同一记录在队列拥塞时重试。
- 四轮命令为零、实测小于 10 pulse/s 且不在 RUNNING 状态持续 500 ms 才上传；
  整车 END 等待 PID 上传结束后发送，保持 PID_BEGIN→数据→PID_STATS→PID_END→END 顺序。
- 定点精度 0.1，范围 -3276.8～3276.7；裁剪/非有限数计数可见，记录总输出不能代表实测电压。
- 网页增加开始/停止/下载/协议自测、四轮速度与输出曲线、实收/应收帧数和缺口显示，
  收到停车数据自动使用现有分析与 AI 候选流程。自测需断开实车，不代表无线硬件通过。
- Python 接收器同时支持旧文本和新二进制，按碎片重组、校验 CRC，转为兼容 PID CSV 和
  WebSocket 文本；后续独立 PID 文件自动编号，保留 PID_STATS。仓库 PID 分析入口复用已有解析。
- PASS：ULog 测试新增 20 秒保留、提前/整车结束顺序、停车门控、200 Hz 实时、
  生产异步队列饱和重试；C→Python 1/7/181字节分片、2000帧、CRC恢复、持久关闭；
  网页 20秒协议自测、C→JS字段/符号/时间核对、CRC恢复及已有网页回归；
  tests/race、Keil 完整构建、JavaScript/Python语法及 git diff --check。
- Keil 最终完整构建：0 Error、0 Warning；Code=56984、RO-data=8976、RW-data=400、ZI-data=70120 字节。
- NOT_RUN：BT10持续200Hz吞吐、网页真实GATT按键与串口双向联调、TIM6最坏耗时/抖动、
  高负载视觉与机构并行、实车曲线和参数效果。没有执行烧录。
- 浏览器 file:// 自动预览被工具策略拒绝；DOM/Canvas 主机测试不等于浏览器视觉验收。
- 记录为 RAM 暂存，掉电丢失；当前没有 BLE 应用层确认/自动补传机制。
  不承诺断链无丢帧或硬件完全无时序影响，必须检查实收帧数与 PID_STATS。
- 使用步骤与二进制布局详见 tools/BT10_BLE_RECEIVER.md。


## 24. 比赛流程与日志审计（2026-11-21）

本次核对正式 APP_MODE_RACE 构建、AppRace/任务计划、AppRuntime、TIM6、USART2 路由和
ULog43/PID Burst/网页解析调用链。结论是日志传输与解析主机测试通过，但当前比赛业务
没有接成两批物料到返回启停区的完整执行链，不能宣称日志已通过整场比赛验收。

已修复：ULog43 ch10～13 原来使用 %.0f，导致低速纵/横向实际值和目标值丢失小数，
例如 0.1234 m/s 被写成 0。现在使用 %.4f；ch37 右后轮目标由整数改为 %.1f，
与 FL/FR/RL 保持相同精度。字段位置、43列格式、频率、波特率、控制参数和资源均不变。
现有主机测试增加正负低速及四轮目标/实际值的 CSV 反解析校验；先复现 FAIL，再修复为 PASS。

现有功能边界与审计时问题（故障PID补传已在第25节修复，其余问题仍待处理）：

- 正式配置 RACE_QR_FIELD_FRAME_CONFIRMED=0，按键启动会报配置故障；这是未完成场地标定的
  安全门，未擅自打开。RACE_MATERIAL_ALIGN_ENABLE=0，相机及抓取位标定也未就绪。
- 开启场地确认后的当前执行路径是二维码路线到公共点，随后在当前任务为 PICK 时直接
  启动一次 PickFsm，再推进一次计划索引；没有原料确认成功后再夹取的完整业务门控，
  更没有两批粗加工、取回、暂存、码垛和返回执行。RaceTaskPlan 只是生成动作清单。
- AppRace_LogFinished 当前用 RACE_DONE 加机构不忙作为局部结束条件，未检查任务清单全部
  完成或车体进入300×300 mm启停区；会关闭普通日志，不代表整场比赛完成。
- 可选原料导航代码的 material_start_after_qr 判断放在 Race_Tick 之前，previous_state
  刚从 s_race.state 复制，两者此时不可能分别为 RUNNING/DONE，因此入口未正常接通。
  即使移动判断，还需同时解决公共点直接夹取、局部 DONE 停录、动作阶段可观测性和控制权。
  本次未擅自打开开关或重写比赛主线。
- PID 停车门控使用实际轮速<10 pulse/s；取消/故障导致 AppRace_ControlTick 返回0后，
  TIM6 不再调用 Motor_Update，Motor_Stop 不清除 actual_speed。若最后轮速>=阈值，
  即使实车随后停稳，软件轮速也可能冻结，导致 PID 待上传和最终 END 一直等待。
  此项在第25节通过终止后零目标/零输出确认修复；不伪造轮速，不把输出归零当作物理停稳证据。
- ULog43 记录全局路线状态/动作索引和计划索引，不含 PickFsm/原料视觉对准的完整子状态、
  批次/颜色/工位/物料确认事件；网页不能凭当前字段完整识别用户描述的所有比赛阶段。
- 普通日志开机2秒后20Hz发送，结束/取消/故障后锁止到复位；前2秒故障可能没有任何日志。
  PID 为显式开启的20秒100Hz RAM缓存和目标200Hz实时流；有待补传时 END 延后。
  BLE 断链无应用层自动补传，RAM掉电不保留；TF外设文件关闭仍须其独立协议。

验证结果：

- PASS：tests/ulog/run.ps1（含低速精度、四轮CSV、20秒缓存、异步队列、停车门控、END顺序、
  C→Python分片/CRC及流程测试）；tests/race/run.ps1；node viewer/test.cjs；
  node --check viewer/viewer.js；python -m py_compile tools/bt10_ble_receiver.py。
- 网页测试初次与 ULog 测试并行运行时读取了正在重写的 tmp/pid_wire_test.bin，出现缺表头
  FAIL；ULog 测试结束后顺序重跑 PASS。后续共享该夹具的测试须顺序执行。
- PASS：Keil UV4/ArmCC 构建，0 Error、0 Warning；Code=56984、RO-data=8976、RW-data=400、
  ZI-data=70120；git diff --check。
- NOT_RUN：真实BT10持续吞吐、浏览器GATT、TIM6最坏耗时、取消/故障后真实停车补传、
  OpenMV/机构并发、整场比赛与TF落盘。未执行烧录，不声称对比赛完全无时序影响。


## 25. 故障/取消后的 PID 补传解锁（2026-11-21）

- 使用最小日志侧补丁：AppRuntime 在 RACE_FAULT/RACE_ABORTED 时只读检查四轮
  target_cmd、target_speed 和 output 均严格为0，填写内部快照 terminal_outputs_stopped。
- 仅当普通日志已结束并请求最终停止时，PID上传允许使用该确认替代冻结的 actual_speed。
  继续复用原有连续500ms等待、非阻塞发送和 PID_END→END 顺序；确认丢失会重新计时。
- 正常运行/普通停车与开始采集的低轮速门控保持不变。该确认不能启动新采集、恢复控制、
  改写反馈或证明物理静止；车辆可能仍有惯性滑行，补传只发送已冻结数据。
- 未修改 AppRace/RaceFsm/PickFsm、Motor、主程序中断调度、PID、前馈、引脚和USART资源。
  ULog43、二进制包和网页协议均不变，无需修改网页或额外用户操作。
- 回归先复现 FAIL，修复后 PASS：故障/取消后轮速冻结300 pulse/s仍上传10帧并结束；
  未结束/未确认时拒绝上传，499ms内不上传，确认撤销后重新等待，结束后拒绝重启。
  tests/ulog（含20秒缓存、生产异步队列、C→Python、开关编译）、tests/race、
  node viewer/test.cjs、git diff --check 均PASS。
- Keil UV4/ArmCC：PASS，0 Error、0 Warning；Code=57200、RO-data=8976、RW-data=400、
  ZI-data=70120。未新增正式源码/头文件/目录，也未烧录。
- NOT_RUN：实车故障/取消后BT10补传、真实PWM归零与惯性滑行、TIM6最坏耗时和整车验收。
  第24节其他比赛流程问题仍保持未完成状态。


## 26. 解耦持续实时 PID 与 20 秒缓存（2026-11-21）

此节取代第23/24节及旧使用说明中“满20秒自动停止PID采集”的行为描述。

- 保持普通 ULog43 20 Hz 自动记录；显式 @PID START 成功后，PID 实时发送目标
  200 Hz，直到 @PID STOP 或整体停录，不再受缓存容量限制。START 的停车/预热门控不变。
- 同时用原有56,000字节RAM以100 Hz循环保留最近2000帧；写满仅覆盖最早帧。
  STOP/整体停录冻结缓存，既有停车500ms门控及故障/取消后零目标/零输出兜底保持不变，
  然后按时间顺序上传；PID_END之后才允许最终END。停止采集不控制车辆停车。
- PID_ARMED 增加 cache=rolling，PID_STATS 增加 overwritten 正常覆盖计数，
  live_drop/CRC缺口独立表示发送/接收完整性。36字节包、量化精度与原有解析保持兼容。
- 网页实时图保留最近4000帧并显示累计数；IndexedDB升级v2，保留旧仓库，
  新会话约1秒/64KiB文本分段写入且事务失败保留待写数据。移除无限增长的bt10.raw副本。
  完整实收200Hz PID和停车100Hz缓存分开下载，均支持原PID分析；会话导出保留全部混合原文。
- 记录仍受浏览器配额和电脑资源约束；异步关闭可能丢失未提交尾段，BLE断链不自动补回
  200Hz历史。浏览器窗口4000帧、MCU最近20秒缓存、电脑完整实收会话是三个不同边界。
- 修改范围限于既有 Hardware/bsp_ulog.c/.h、viewer源文件及生成HTML、现有测试和文档；
  无新增/删除/移动正式源码和目录；未改比赛流程、控制器、PID/前馈、资源或1ms/10ms调度。
- PASS：ULog/race主机回归、异步队列饱和、C→Python分片/CRC与连续360.03秒72006帧
  （含u16序号回绕）、最后2000帧342040～362030ms的顺序和完整性；网页30秒模拟、
  C→JS同一连续夹具、4000帧显示窗口与72006帧导出、旧仓库升级、6000帧分段保存、
  事务失败重试不重复、首次打开失败后重试、排队END选择新会话、分段删除；JS/Python语法。
- 网页测试最初仍断言旧模拟终点20000ms而实际为30000ms，出现FAIL；更新为30秒实时/
  最近20秒缓存预期后重跑PASS。共享夹具仍按ULog完成后再执行网页测试。
- PASS：Keil UV4/ArmCC，0 Error/0 Warning，Code=57240、RO-data=9004、RW-data=404、
  ZI-data=70124；静态RAM只增加8字节；git diff --check。
- NOT_RUN：烧录、真实浏览器/GATT/磁盘配额与长期后台保存、BT10持续吞吐、TIM6最坏耗时、
  视觉/机构并发与整车验收；第24节尚未实现的比赛业务不因本次解耦变为完成。


## 27. 蓝牙在线PID读写与真实参数基准（2026-11-21）

- 用户明确授权在线改PID。新增GET/SET到现有bsp_ulog解析链，应用运行层通过注册处理器
  独立拥有参数和停车检查。FL/FR/RL/RR速度环、X/Y/TH位置环均可读取并单通道原子改Kp/Ki/Kd；
  默认参数不变。Motor新增只读配置接口返回实际编译周期、前馈/死区/斜坡/低通/kick。
- SET要求READY或业务已完成DONE、速度模式、四轮零目标/零输出、有限实测速率<10pulse/s
  连续500ms；拒绝运行/故障/取消、Tune模式、位置控制、越界/非有限值、旧版本、采集/待上传。
  修改只重置对应PID历史，版本递增；不改目标、轮序、前馈、限幅、姿态、硬件或比赛状态。
- 普通END仍锁止日志。显式参数GET/SET可在END之后应答，不重启日志或比赛；网页控制回复
  不进入数据仓库。主循环解析预算32字节/一次最多一条命令，RX中断只排队，TX沿用非阻塞队列。
  已执行SET的应答受拥堵会保留重试，不重复应用；浏览器超时也不自动重发。
- 网页连接后自动读七组实际值，显示周期、前馈和限幅等；写入执行GET→带版本SET→GET确认，
  读回一致后才显示成功。支持上组参数填入回滚、本机保存值重新载入（仍需点击写入确认）。
- 每次采集输出七组PID_USED真实快照；实时/停车CSV与Python独立文件均保留。候选按选中轮子
  指标和本轮快照计算，避免默认手填值或四轮均值冒充该轮参数；快照缺失/混用或运动样本不足
  时不提供直接填入。位置环本次为手动读写，不能使用速度环候选。DeepSeek代理保留真实参数上下文，
  仅复核排序，不写车辆；未调用付费外部API验证。
- RAM写入不持久化至Flash；复位恢复源码默认。下一轮按原比赛流程人工复位、网页读取、载入
  本机保存值、写入读回确认、再开始采集/原按键启动。不能声称自动重跑或跨断电保留车端参数。
- PASS：tests/ulog（直接编译实际AppRuntime参数段和Motor编译常量，覆盖七组GET/SET、
  499/500ms、运行/故障/残余输出/NaN拒绝、版本重放/范围/分片/长报文、采集忙、END后请求、
  异步满队列SET只执行一次）；race原有回归；C→Python/JS参数协议与导出快照；
  网页七组读取、20字节发送串行、SET后GET、版本/数值不匹配、超时/迟到包/断链与本机回滚。
- 修复测试中发现的GET请求/READ回复名称匹配错误；初次端到端测试卡住（FAIL），修复后PASS。
  新测试IRQ桩初次与现有flow定义冲突、异步测试格式告警导致FAIL，改桩声明/语句后完整重跑PASS。
- PASS：Keil UV4/ArmCC 0错误0警告，Code=65028、RO-data=9404、RW-data=428、ZI-data=70572；
  JS/Python语法与git diff --check。未新增/移动/删除正式源码或目录；未烧录。
- 工作区原有Config/race_config.h和MDK-ARM/GongChuangSai.uvprojx改动及pid_burst_demo.csv保留，
  不纳入本次提交；Keil是在当前工作区配置下编译，不能冒称这两项也已同步远程。
- NOT_RUN：真实BT10/GATT读写、实车连续停车门控与修改后响应、控制最坏耗时、重启后人工
  重应用与整车验收；原有未接通的比赛任务链仍未由本次参数通道实现。

## 28. PID辨识/预测与DeepSeek证据分析v2（2026-11-21）

- 根据用户实车日志/DeepSeek评分普遍不足40的反馈，确认旧算法固定比例产生候选、对所有候选
  重复扣旧日志指标分数，既没有辨识电机，也没有验证候选响应。该方法被替换，不能将旧分数
  与新指标指数当作同一标尺，不能声称算法更新会让车辆实际性能自动改善。
- 仅更改既有viewer源文件/生成v3/v4网页、DeepSeek代理/启动器、相关测试和长期文档；
  无新增/删除/移动正式源码或目录。固件、默认PID/前馈、采样/传输、比赛流程和资源完全未修改。
- 现在分开显示本轮实测表现、模型测试误差、候选预测；修复减速滞后冒充超调、短暂入带冒充
  稳定、缓慢目标漂移冒充平台的指标错误。真实时间质量单独保留；5/6ms量化可重采样。
- 实际总输出→实测速率辨识带延迟ARX和输出误差模型，Huber/变量投影、60/20/20顺序划分；
  测试段不参与拟合/选模，尺度来自训练段。缺输出/时间、恒值激励、乱序/缺帧、独立预测失败
  会停止推荐。还以实测反馈审计实际控制器，并要求原PID完整闭环重放足够吻合。
- SIMC PI种子+局部搜索，每个候选独立模拟现有并联PID、条件积分、前馈、kick、同向限制和
  slew；目标已过斜坡、有效模型已含低通，不重复叠加。限制单次±20%和固件范围，有限扰动
  场景都不退化且中位目标函数改善≥2%才允许填表，仍须原在线停车写入/读回确认。
- 新增所选轮子的文件目标/实测/输出图、可用时的预测叠加、正反向/零目标及停滞诊断。
  长图保留时间桶极值；独立模型最多最后12000帧，并缓存辨识结果；不混用其他轮子的指标。
- DeepSeek v2接收真实参数、控制器审计、分段、最多160个时序包络、模型验证和候选预测，
  不再主观重打分。AI可提出最多4组参数，代理和网页校验边界并本地仿真复核；模型失效只诊断。
  迟到/越界/非有限提案拒绝，输出转义；不自动写车。健康接口advisor_version=2，启动器只会
  重启经过命令行确认的本项目旧Python监听进程，避免新网页连接旧代理。
- 已联网读取GEKKO、SysIdentPy、python-control、simple-pid、arduino-pid-autotuner、PidTuner
  和SIMC作者说明；参考方法由本项目独立实现，未复制第三方源码或引入新运行依赖。
  参考链接、目标函数、阈值、模型适用限制详见tools/BT10_BLE_RECEIVER.md的v2章节。
- 用户提供真实PID CSV只读分析：4133帧/20.906秒，平均197.65Hz、5/6ms，无时间戳跳帧。
  七组真实参数齐全；FR/RL饱和13.43%/15.12%，存在大输出低轮速；控制器输出审计基本吻合，
  但四轮简化电机模型均未通过独立验证，不能承诺该日志已能自动给出可靠最优参数。
  文件未加入Git；原有比赛配置、工程排版和pid_burst_demo.csv的内容哈希保持不变。
- PASS：ULog/race回归、独立已知延迟/噪声模型恢复、测试段变化拒绝、数据不足/缺输出/恒值/
  坏时间拒绝、候选逐项预测与步幅/改善检查、文件曲线及原有日志仓库/参数通信、AI模拟提供者/
  证据传递/提案/迟到/转义、真实4133帧日志回归、JS/Python/PowerShell语法、git diff --check。
- 初次网页测试仍要求旧4帧样本生成3组候选（FAIL），更新为数据不足不得推荐后PASS；
  AI模拟提供者测试的中文断言受Windows PowerShell管道编码影响FAIL，改为ASCII协议断言后
  ULog完整重跑PASS；真实JSON报告读取初次使用系统GBK失败，明确UTF-8后报告核对成功。
- Keil NOT_RUN（本次未改固件）；真实新参数效果、BT10/GATT、控制时序、浏览器视觉验收、
  旧代理进程迁移与付费DeepSeek网络请求仍NOT_RUN。没有烧录或驱动车辆。

## 29. 四轮PID统一编辑和一键写入（2026-11-21）

- 用户要求避免逐轮切换输入。既有PID页增加统一Kp/Ki/Kd填入四轮、四行分别编辑、
  载入四轮最新读回/本机保存/各轮上次写入前值，以及一键写入并全部读回确认。
- 复用既有单轮GET/SET协议；校验全部输入、同版本四轮停车预检，再逐轮SET/GET，
  最后同一最终版本复读四轮。操作中禁用参数编辑和重复操作，不修改位置环和前馈配置。
  没有新增固件原子批量接口，失败可能部分生效；中止后标明逐轮确认/未确认/未写入，
  清空可能过期的读回表，必须重新读取，不自动重发或回滚。已确认值按轮保存到本机。
- 场地适配边界写入界面和说明：当前地面/轮胎/载重/电池下逐轮辨识与独立验证，
  改参数后还须低速启停、正反向、横移多次实测。单轮候选不得当四轮已验证参数；
  编码器不能独立验证打滑后的真实地面位置。用户现有4133帧日志模型仍未通过，不虚报最优PID。
- PASS：网页构建、JS语法、ULog/race回归、网页交互/仓库/AI原有回归和用户真实CSV回归；
  新增四轮统一/分别编辑、全量输入/停车预检、顺序写入/最终版本复核、本机载入、
  第三轮拒绝/实际SET后丢ACK/最终版本变化中止测试；git diff --check。
- 本次仅既有网页源文件/生成v3/v4、相关测试和文档变化，无正式文件新增/删除/移动。
  原有race_config.h、uvprojx与pid_burst_demo.csv哈希不变且不提交。无固件修改，Keil NOT_RUN。
- 浏览器视觉验收SKIP：浏览器工具拒绝file://，只允许HTTP/HTTPS，未绕过限制。
  真实BT10四轮写入、部分失败后人工核对、新参数在场地的效果仍NOT_RUN；未烧录或驱动车辆。

## 30. 独立底盘速度/PID采集构建（2026-11-21）

- 用户授权新增 `App/app_pid_test.c/.h`、`PID_Test` Target。`APP_PID_TEST_ENABLE` 默认0；
  `APP_RUN_MODE=4` 与测试启用必须成对，和比赛/普通模式及 MOTOR_TUNE 冲突时编译拒绝。
  AppRuntime 独占接入，复用现有 PE0 消抖、体坐标速度入口、IMU、TIM6 和 USART2 日志；
  不启动比赛、Square、Tune、D36、视觉或机械任务，不引入新控制器或协议。
- 默认 0.03 m/s 纵向，初始零速1s，三组正2s/零1s/反2s/零1s，末尾零1s；名义20s、25s总超时。
  横向与0.06/0.09配置可选；独立极低速0.006/0.012配置正反各4s，名义32s、40s总超时，
  需普通档实机验证后再启用，所有档位均 NEED_HARDWARE_TUNING。
- 上电IDLE，IMU有效且预热/偏置就绪、真实停车500ms、网页采集实际设防后，只能物理短按释放开始。
  运行中按下取消；结束、超时、失效或采集中断均调用既有停止路径并锁存至复位。
  中间零速不重置PID。ISR仅保留250ms主循环紧急切断，业务推进在Poll；TIM6 1ms/10ms、
  速度PID内部5ms、实际PID/前馈/斜坡/方向/轮径/引脚/硬件资源未改。
- 测试状态单独输出到现有日志快照，不伪造比赛状态；运行时含零速段禁止停车补传/写PID。
  停止后不清零actual_speed，继续测速，零目标/输出且实际轮速<10pulse/s后沿用500ms上传；
  无旧反馈兜底。DONE可按既有条件写RAM参数，取消/故障只读；真实停车条件不满足则等待，不冒充停稳。
- ULog43列、PID包/CRC、PID_USED、200Hz实时/100Hz最近20秒缓存及网页均未改。
  使用方法、状态/原因、人工试验元数据记录见 `tools/BT10_BLE_RECEIVER.md` 的 PID_Test 章节。
- PASS：tests/ulog（实际测试源、实际Runtime参数/快照/安全桥接代码与按键消抖，覆盖六种配置、
  逐阶段方向/幅值/时间、三组一次、回绕、取消/超时/故障、未设防拒绝、上传/END和参数门控）；
  tests/race；既有异步队列、跨语言协议、连续72006帧/最近20秒回归；最终diff检查。
- PASS：UV4/ArmCC双Target完整Rebuild，均0 Error/0 Warning。PID_Test尺寸Code=46592、
  RO=1832、RW=392、ZI=67768；比赛Code=65028、RO=9404、RW=428、ZI=70572，与原体积一致。
  uVision会合并Target文件列表，已在比赛Target显式IncludeInBuild=0；比赛编译日志、
  链接输入及Map均无测试对象/函数/状态，原有芯片/编译选项/工程源引用不变。
- 测试首次错误使用0.01m/s验证0.006档限速拒绝（FAIL），改为确实更低的0.001阈值后完整重跑PASS。
  初次Map检查发现比赛编译空测试对象（FAIL），显式排除后完整Rebuild/Map检查PASS。
- 工作区原有race_config.h场地确认修改、uvprojx原App组排版及pid_burst_demo.csv均保留，
  不纳入本批提交；uvprojx仅提交Target/显式排除增量。编译基于当前工作区，不声称原有场地确认已同步。
- NOT_RUN：烧录、真实车轮动作/停稳/按键/漂移、BT10持续吞吐与采集、现场低速/极低速适用性、
  TIM6最坏耗时和整车验收。没有实测数据时不推荐自动调参；本批不自动进入下一项工作。


## 31. 两米空间单方向辨识激励（2026-11-21）

- 用户确认约2m净运动空间。PID_Test普通默认L/M/H=0.015/0.030/0.045m/s。
  A=LMLHMH、B=MLHLMH、C=HMLMHL；每组六段0.5/1/1.5/0.5/1/1.5s，ABC三遍。
  激励54s、首尾零速各1s、总56s、超时70s；早先58.5s口算有误，按逐阶段测试纠正。
  名义单向位移1.62m，不保证实际停车包络，需人工核对车身及剩余约0.38m余量。
- 新方向+1/-1与现有纵/横轴分别配置运行；三档有限且严格递增、不超底盘限速。
  SPEED_MPS仅用于原极低速诊断（32s/40s超时不变）。普通步骤0..55；
  Status.speed_mps表示最高档，不是即时目标。无中途反向/重置PID。
- 物理启动/取消、采集设防、安全与停车门控不变；无比赛控制、PID/前馈、周期、硬件或日志协议改动。
  须保存200Hz全程实时CSV，20s缓存不可代替。低速停滞或模型验证失败仍不得推荐自动调参。
- PASS：ULog/race主机回归（11配置，含非法档位拒绝、轴/方向/54阶段、时长/位移、
  时间回绕、迟到不跳段、取消/故障/超时、物理启动与日志完整链路）；git diff --check。
  UV4/ArmCC双Target Rebuild均0错误0警告，比赛Map无AppPidTest/测试对象，比赛体积不变。
- 初次时长断言仍用错误口算60500ms导致FAIL，修正为逐阶段合计56000ms后重跑PASS。
  说明文档读取初次受默认GBK影响失败，明确UTF-8后完成。无新增/删除/移动正式文件。
  原race_config.h/uvprojx/CSV哈希保持，不纳入本次提交。NOT_RUN：烧录、实车、蓝牙持续采集、
  模型通过率及2m场地适用性/TIM6最坏时序，未替用户硬件验收。


## 32. PID建模审查整改（2026-11-21）

- 对照用户提供的d0afce9源码审查报告，确认并修正候选仿真时序：先用u[k-1-delay]推进y[k]，
  再由当帧r[k]/y[k]计算u[k]。审计与候选复用同一JS控制步骤，匹配真实Motor.c的P/I/D、
  条件积分、前馈、kick、同向约束、限幅和slew。不同候选共用实际基准推定的初始状态。
- 不再把100Hz缓存插值为200Hz整定证据。仅完整200Hz实收样本允许建模；5/6ms毫秒量化下
  保留全部原样本，按固件5ms控制帧序号计算，另存原始时间戳用于绘图，禁止补帧/插值制造状态。
  原TIM6/电机周期参数不改；控制时间轴不同于墙钟时间，实测约197.6Hz不能声称物理精确200Hz。
- 保留60/20/20训练/选模/测试及25%/15%阈值；增加测试段正/反方向和低/较高速度分组误差，
  n>=40分组自由运行>25%拒绝。显示训练方向、目标范围、最后12000帧使用/省略数。
  原基准闭环重放门槛35%收紧为25%，逐帧输出审计8%门槛保留且要求时序对齐和有限误差。
- PID页增加另一轮200Hz验证CSV：冻结原模型、使用另一轮实际输出预测，不重新拟合。
  相同数值表、坏时间/缺输出/激励不足/100Hz验证拒绝；跨文件或分组误差失败清空候选。
  无外部验证仍可有单文件待复测候选，明确标记尚无跨试验证据；不能证明文件来自独立物理试验。
  更换主文件清除验证、更换验证使等待中的AI过期；失败验证不会污染原模型缓存。
- SIMC/P-I网格之外加入有界P-D种子及两轮坐标细化，含原Kd=0时的小D搜索；不扩大原参数边界，
  不降低候选改善/压力检查要求。不承诺全局最优、鲁棒稳定或实车效果。
- DeepSeek v3接收方向/速度范围、分组和外部验证证据，后端拒绝未对齐、缺重放或重放>25%、
  外部验证失败时的提案。网页拒绝旧代理，原启动器只按既有进程身份校验方式升级本项目旧代理。
- 时间回退提示具体帧/前后时间，混合会话不计算有效平均频率；零反馈明确先查编码器/驱动/机械。
  实车24772帧CSV检测第10232数据帧75.433→14.894s复位混合，四轮均拒绝整定，RR零反馈；
  旧4133帧文件也实际重跑回归。原文件仅只读，未纳入Git，不伪造可靠自动参数。
- PASS：真实Motor.c由GCC编译，与JS比较1600个周期的FF/P/D/积分/误差/kick/最终输出（允许
  float/double数值容差0.04/1000），覆盖正反转/零速、斜坡、积分限幅、抗饱和、同向约束/slew；
  主机HAL桩不是实际中断/ADC/编码器验收。合成独立延迟/噪声模型、跨试验通过/失败/常值、
  200Hz原样本/100Hz拒绝、文件/验证切换/迟到AI、原仓库/蓝牙/四轮写参、ULog/race全部回归。
- 初次新增C桩的换行转义处理导致编译FAIL，去除多余二次替换后完整重跑PASS。
  PASS：网页构建/v3-v4一致、JS/Python/PowerShell语法、git diff --check。无正式文件新增/删除/移动。
- 边界：初始积分/kick仍未知；一阶模型仍有闭环噪声/摩擦偏差，未新增分方向独立拟合引擎。
  ±20%压力情景尚非多轮统计置信区间；位置环自动整定/外部真实轨迹评价、参数实车改善连续学习
  尚未实现，需要相应外部位置与成组实验数据，不能拿轮速模型冒充。
  未改固件/默认PID/前馈/硬件资源，Keil NOT_RUN（本次无固件改动）；实车时序、蓝牙吞吐、
  新参数效果、真实跨试验泛化、真实DeepSeek付费请求/启动器进程迁移均NOT_RUN。
# 2026-11-22：关闭 KICK 并增加可调低速闭环死区验证

- `Control/Motor.c` 暂时旁路 KICK 累加、衰减和输出叠加，`kick` 字段仍保留为零值以兼容现有日志、读取和网页协议；普通速度 PID、前馈、持续死区补偿、输出限幅和调度不变。
- `PID_Test` 新增动作 6：1 秒零速、8 秒恒定低速、1 秒零速。网页可设置 1…20 cm/s，并选择前进、后退、左移或右移；通过 `@PID TESTCFG` 配置后再启动动作。该动作使用闭环 PID，专门观察死区补偿是否足以启动、是否导致启动后速度偏高；最高速度时名义运动距离约 1.6 m。
- `TESTCFG` 只修改 PID_Test RAM 中的测试目标，不能在动作运行中修改；不要求先启动高频 Burst，但实际运动仍要求原有采集、停车、IMU 和故障门控。比赛 Target 不编译测试动作。
- 主机测试覆盖 KICK 关闭后的固件/网页控制器一致性及低速配置解析；Keil、烧录、BT10 实车低速和四轮机械验证仍为 `NOT_RUN`。

## 2026-11-23：低速 PID 测试加入麦克纳姆 X 型斜向

- `@PID TESTCFG <id> <speed_cmps> <direction>` 方向 6~9 分别表示前左、前右、后左、后右斜向。
- 固件将合成平移速度按 `vx=±v/sqrt(2)`、`vy=±v/sqrt(2)` 分解，保持输入速度为车体合成速度，不改变比赛流程或底盘调度。
- 网页方向选择、协议校验和主机解析测试已同步；斜向实车方向、轮速一致性和机械安全仍为 `NOT_RUN`。

## 2026-11-23：自动低速死区辨识阶梯动作

- PID_Test 动作 7 从当前四轮死区补偿起步，开环 PWM 每 100 ms 增加 5；检测到沿所选方向运动后每 100 ms 递减 5，直至停车。
- 网页使用 200 Hz 实时帧计算起动 PWM 和最低稳定匀速 PWM，仅生成建议，不自动写入 PID 配置；比赛流程和普通控制不变。
- 实车运动阈值、四轮死区结果和安全性仍为 NOT_RUN。

## 2026-11-23：修复自动低速死区阶梯节拍

- 修复动作 7 被通用初始阶段 1000 ms 规则覆盖的问题；现在 5 PWM 阶梯确实每 100 ms 更新一次。
- 开环输出更新置于中断临界区，避免与 1 ms 电机更新并发读写。
- 主机 ULog 回归通过；实车运动与测速仍为 `NOT_RUN`。

## 2026-11-23：修复测试完成后的 NOT_READY 复位

- `Motor_Stop()` 现在同步清零 `actual_speed`，避免测试结束后保留上一轮反馈导致 `TEST_RESET` 永久返回 `NOT_READY`。
- 仍保留原有 500 ms 停车安全门；未修改比赛流程、默认 PID 或调度。

## 2026-11-23：PID 高频日志加入实时电压信号

- USART2/BT10 新增独立 PID_VOLT 二进制帧（kind=3），不改变原 36 字节轮速帧和 ULog43 43 列格式。
- 帧内记录驱动 VIN 与主控 VIN，单位 0.01 V；来源为现有 Vbat 滤波值，实际更新约 10 Hz，网页按时间戳合并到 PID CSV 并显示电压曲线。
- 实时电压只增加诊断数据，不参与控制、不修改比赛流程；Keil、烧录、实车电压校准仍为 NOT_RUN。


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

## 2026-11-28：修复路线测试被高频采集门控误停

- 修复动作 8 启动后的下一次主循环仍按 PID Burst 检查采集状态、导致路线测试被置为 `CAPTURE` 故障并立即停车的问题。动作 8 现在只要求普通 ULog 正在记录；动作 0…7 继续要求 PID Burst。
- 新增主机回归断言，确认动作 8 连续两个主循环仍保持 RUNNING。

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
## 2026-12-01：视觉启动超时诊断与空闲预览恢复

- 用户实测 RING_CAMERA_TIMEOUT：有效帧0/错帧0，RX已开启，RX/TX故障0。只能证明STM32未解析到完整相机帧，不能证明串口双向接通，也不能把错过一次READY确定为根因；原CANCEL→IDLE握手及2秒超时保留，不用周期READY绕过握手。
- 将用户preview_fixed包中的空闲预览、LCD同步SPI配置和get_pixel元组调用合入现有OpenMV三文件目录；空闲snapshot异常后禁用本次启动的空闲预览，命令循环继续响应CANCEL/STATUS。任务识别仍进行真实取帧，不因预览失败伪造图像结果；相机原生永久阻塞仍不能由Python异常捕获恢复。
- OpenMV IDE增加VISION UART3 READY 115200、VISION RX CANCEL及VISION TX空闲应答打印，区分程序未启动、下行未达和上行未达。TX打印只代表软件已尝试写串口，不证明线路交付。上传当前目录的main.py/utils.py/config.py，不再使用原压缩包覆盖本轮修复；config.py未变。STM32/网页未改，本轮不要求重新烧录STM32。
- PASS：tests/race/run.ps1完整回归（实际OpenMV主循环注入空闲取帧异常，确认只尝试一次且CANCEL/STATUS仍响应、没有周期READY）、Python语法检查、git diff --check。Keil SKIP（无STM32修改）；真实相机运行、UART接线、耗时和网页启动恢复NOT_RUN，未烧录或发车。
