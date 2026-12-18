---
{"dg-publish":true,"permalink":"/sim-motion-drive/","tags":["gardenEntry"],"dg-note-properties":{}}
---

### 一、硬件与被控对象
- 电机类型：PMSM / BLDC / 感应电机 见 [...\plant\Init_plant](D:\project\sim_motion_drive\plant\Init_plant.m)

- 控制目标：位置 / 速度 / 转矩
- 传感器：电流、编码器、母线电压
- 控制器：TI F28379D、PWM 频率、ADC 采样方式
- 功率级：三相逆变桥、死区、保护电路

### 二、控制架构
- 位置环 → 速度环 → 电流环
**`Pos_spd_control`模块**均由主cpu运算得到。
#### **位置环**
![Pasted image 20261118094833.png](/img/user/images/Pasted%20image%2020261118094833.png)
1. Position_measurement包含传动比转换。
2. Position_calculation:![Pasted image 20261116102123.png](/img/user/images/Pasted%20image%2020261116102123.png)
	其中SimulinkBlock_TrajGen_3ad找不到S-Function函数，系统运行时调用的是.mexw64文件，即编译后文件。
	ctrl_position_measurement给terminal了，所以目前是个开环。
	jerk是加速度微分。标橙的变量在modules里定义。
3. 变体源部分可选择debug模式，用阶跃作位置参考值，同时前馈的速度参考值为0
4. PI_arw_pos:
![Pasted image 20261116111759.png](/img/user/images/Pasted%20image%2020261116111759.png)
	输出速度修正量。
	Anti-Windup法抗积分饱和：
	![Pasted image 20261118095652.png](/img/user/images/Pasted%20image%2020261118095652.png)
	`ctrl_kp_position=0.7，ctrl_ki_position=0`
#### **速度环**
![Pasted image 20261123100114.png](/img/user/images/Pasted%20image%2020261123100114.png)
1. 速度环同样包含前馈控制+反馈控制，结构同位置环。`ctrl_kp_speed=0.22，ctrl_ki_speed=50.`
2. 当前`ctrl_torque_loop_en=0`，执行速度环。`ctrl_iq_loop=0`，理论上是否这里也会有类似速度环结构的转矩调节器。
3. `exicitation control`中`ctrl_id_set`直接由`cla_speed_meas`赋值，单位Hz，这个值是由电机模型输出`eQEP_speed_meas`，机械角度转换为电角度，经过传动比和单位换算（k=1/2/pi,rad/s-->Hz）得来的，没有其他处理。（?）
4. 当前id_set=0，将在Tq_control_CLA模块进一步处理。
5. **加速度前馈** 
	![Pasted image 20261123134903.png](/img/user/images/Pasted%20image%2020261123134903.png)
	- `ctrl_iq_offset=k*ctrl_speed_set`
	- `ctrl_iq_pulse`首个传递条件`ctrl_speed_target~=0`。在加速度前馈启用时，将会是个阶跃信号，之后作为额外iq_ref的初值与判定条件。当前 `ctrl_FFC_gain_a=0`，加速度前馈关闭。
	- 分 acceleration 和 deceleration，`ctrl_acceleration_set=10, ctrl_deceleration_set=20`（负载特性不对称? 需要手动选择）。
	- `ctrl_iq_offset`和`ctrl_iq_pulse`在下一个模块将被命名为`cla_iq_offset`和`cla_iq_pulse`。
	

`Tq_control_CLA`模块在CLA。需要把这个子系统里的代码编译并分配到 CLA 的专属内存（LSRAM）中去执行，在仿真中并没有作区分。[控制律加速器 (CLA)](https://dev.ti.com/tirex/explore/node?isTheia=false&node=A__Ab9r7Ln8zLUQPv5MUnzbmg__C28X-ACADEMY-CN__hMpsP7d__LATEST)
**电流运算**
![Pasted image 20261123141137.png](/img/user/images/Pasted%20image%2020261123141137.png)
**其中id：**
**Flux Controller**:
![Pasted image 20261123165536.png](/img/user/images/Pasted%20image%2020261123165536.png)
-  `cla_psi_set=psi_max`，测试用例（ [...\scripts\open_init_run_plot.m](D:\project\sim_motion_drive\scripts\open_init_run_plot.m)）中存在`cla_psi_set.Value = U_DC/2/(1950*2*pi/60)/ASM.pole_pairs`。
 - `cla_kp_psi=1/cla_R_R*100; cla_ki_psi = cla_R_R/cla_L_M;`
	基于异步电机转子磁链的一阶惯性物理模型推导出来的极点对消（Pole-Zero Cancellation）整定法。  
	异步电机转子磁链的微分方程近似为：
	 ![Pasted image 20261125101208.png](/img/user/images/Pasted%20image%2020261125101208.png)（其中转子时间常数$T_r=L_R​/R_R​$ ​ ）。
	`cla_kp_psi = 1/cla_R_R * 100`：比例增益与转子电阻 RR​ 成反比。这里的 100 是带宽调节系数，意味着你希望磁链环的响应速度是电机固有电气响应速度的 100 倍。
	`cla_ki_psi = cla_R_R / cla_L_M`：积分增益被精确设置为 $R_R​/L_M​$ （即 1/Tr​ ）。这个设置的精妙之处在于，它让 PI 控制器的零点，刚好抵消了电机模型中的固有极点。经过这种整定，原本复杂的耦合系统被简化成了一个纯粹的一阶系统，极大提升了磁链环的动态稳定性和抗干扰能力。 #TODO
- `cla_flux_con_en`在BLDC与PMSM处为0，其余ASM=1，启用flux controller。而在下一个switch中，id~=0则选取前级传递的id_set，即优先级：弱磁/测试 > 内部磁链闭环（ASM 维持磁场） > 默认零值（PMSM 常规运行）。
- disable_id_control:
	![Pasted image 20261123170133.png](/img/user/images/Pasted%20image%2020261123170133.png)
	确保idq_set=0时id_in=0，即ASM不出转矩时关闭flux control。

**其中iq:**
**iq_limitations:**
![Pasted image 20261125110020.png](/img/user/images/Pasted%20image%2020261125110020.png)
- `cla_iq_in`由前馈`cla_iq_offset(k*spd_in) + cla_iq_pulse(仅在速度从0变化或变为0时生效，积分器积decay，用于斜坡衰减，设积分下限0)`和反馈pid`cla_iq_set`相加得到。
	$T=J*\alpha+B*\omega+T_{friction}​​$ 

#### **Flux_Controller**
![Pasted image 20261125150056.png](/img/user/images/Pasted%20image%2020261125150056.png)
current_angle_based_observer:
![Pasted image 20261202165556.png](/img/user/images/Pasted%20image%2020261202165556.png)
- `rotate_coord_sys`是park变换，转换到转子位置坐标系（所以转子磁链动态方程不会出现相对旋转速度）。
- 磁链观测器电流模型
	- 逆 Γ 模型
		原因是T型等效电路参数不可辨识。
		![Pasted image 20261211161727.png](/img/user/images/Pasted%20image%2020261211161727.png)
		
	- ...\sim_motion_drive\modules\Init_Tq_control_CLA.m中定义：
		变换参数：$$a = \frac{L_m}{L_r}$$
		逆 Γ 模型励磁电感：$$
L_M = \frac{L_m^2}{L_r} = aL_m
$$
		定子漏感：$$
L_{\sigma s}= L_m\left(\frac{L_s}{L_m}-a\right)\\= L_s-aL_m\\= L_s-\frac{L_m^2}{L_r}
$$
		变换后的转子电阻：$$R_R = a^2 R_r= \left(\frac{L_m}{L_r}\right)^2 R_r$$
	- 存在TI_toolbox的参数辨识，在仿真中被模型方法覆盖 #TODO
		
	- Simulink模型：
		$$
\frac{d\psi_{dR}^{r}}{dt}
=
R_R\left(
i_{ds}^{r}
-
\frac{\psi_{dR}^{r}}{L_M}
\right)
$$$$
\frac{d\psi_{qR}^{r}}{dt}
=
R_R\left(
i_{qs}^{r}
-
\frac{\psi_{qR}^{r}}{L_M}
\right)
$$
terminal_based_observer（当前选择器未采用）：
![Pasted image 20261214104126.png](/img/user/images/Pasted%20image%2020261214104126.png)
磁链观测器电压模型：
 #TODO

#### 电流环
dq 轴电流 PI 控制 + 前馈解耦补偿
![Pasted image 20261214162807.png](/img/user/images/Pasted%20image%2020261214162807.png)
##### Current Controller

![Pasted image 20261214170129.png](/img/user/images/Pasted%20image%2020261214170129.png)
这里Torque_control指的是电流控制
Kp,Ki:
$$\begin{aligned} \\K_p^{(1)} &= L_d\cdot 2\pi\cdot 500\\K_p^{(2)} &= L_{\sigma s}\cdot 2\pi\cdot 500\\ K_i^{(1)} &= \frac{R_s}{L_d}\\ K_i^{(2)} &= \frac{1}{\dfrac{L_{\sigma s}}{R_s+R_R}} = \frac{R_s+R_R}{L_{\sigma s}} \end{aligned}$$

**被控对象（一阶惯性环节）**
忽略反电势与交叉耦合项，定子电压方程近似为：
$$
u_s = R_{\mathrm{eq}}\,i_s + L\,\frac{di_s}{dt}
$$
![Pasted image 20261216112832.png](/img/user/images/Pasted%20image%2020261216112832.png)
![Pasted image 20261216112938.png](/img/user/images/Pasted%20image%2020261216112938.png)
**？** #TODO
![Pasted image 20261214172019.png](/img/user/images/Pasted%20image%2020261214172019.png)


Voltage_limitation: 
![Pasted image 20261214170233.png](/img/user/images/Pasted%20image%2020261214170233.png)
优先满足 d 轴的电压需求，剩下的电压预算再分给 q 轴


##### Feedforward
![Pasted image 20261216101453.png](/img/user/images/Pasted%20image%2020261216101453.png)
- cla_maxVsMag_pu=1.15/2   (1/根3)
	![Pasted image 20261216102237.png](/img/user/images/Pasted%20image%2020261216102237.png)
- PMSM_feedforward
	![Pasted image 20261216102411.png](/img/user/images/Pasted%20image%2020261216102411.png)
	同步速dq轴定子电压方程:$$
	u_d = R_s i_d + L_d \frac{di_d}{dt} - \omega_e L_q i_q
	$$$$u_q = R_s i_q + L_q \frac{di_q}{dt} + \omega_e (L_d i_d + \psi_p)$$
	提出了后面的旋转项作为前馈值，
- 输出
	![Pasted image 20261216134016.png](/img/user/images/Pasted%20image%2020261216134016.png)
	duty circle(SVPWM): #TODO
	![Pasted image 20261216134217.png](/img/user/images/Pasted%20image%2020261216134217.png)
	包括plant中的voltage_source
	![Pasted image 20261216134916.png](/img/user/images/Pasted%20image%2020261216134916.png)
#### 电机模型
![Pasted image 20261216134446.png](/img/user/images/Pasted%20image%2020261216134446.png)

Plant（共4种）
- ASM_drive_TI_param
	![Pasted image 20261216134747.png](/img/user/images/Pasted%20image%2020261216134747.png)
	电机本体的电气模型（$inverse-\Gamma$ 模型）
		模拟的电气部分全部转为相量形式计算。
	- 定子电气模型
		![Pasted image 20261216164717.png](/img/user/images/Pasted%20image%2020261216164717.png)$\alpha\beta$ 静止坐标系下根据电压产生磁链和电流：$$\frac{d\psi_{s}}{dt}=u_s-R_si_s$$$$i_s=\frac{\psi_s-\psi_R}{L_{s\sigma}}$$
	- 转子电气模型
		![Pasted image 20261216165529.png](/img/user/images/Pasted%20image%2020261216165529.png)
		- IRTF模块是一个park变换，转换到转子参考系
		- 转子电气模型：
			根据定子传递过来的磁场，计算转子内部感应出的磁链和电流：$$\frac{d\psi_{R}^{r}}{dt}=R_R(i_{s}^{r}-\frac{\psi_{R}^{r}}{L_M})$$$$i_R=\frac{\psi_R-L_Mi_s}{L_M}$$
	
	电机本体的机械模型
	![Pasted image 20261216173814.png](/img/user/images/Pasted%20image%2020261216173814.png)
	包括了气隙转矩方程和刚体定轴转动定律：
	
- ASM_drive
- PMSM_drive
- BLDC_drive

负荷模型（共4种）
- load_step
- free_running
- constant_velocity
- TCU_horizontal_axis

- 内环周期、外环周期分别是多少
	电流环带宽500Hz（Kp估计）
	
- 是否有弱磁、MTPA、前馈
- 是否使用无感观测器，还是编码器反馈

### 三、FOC 算法链路
- 电流环 PI：Id、Iq 控制
- SVPWM：生成三相占空比
- 转子角度来源：编码器 / 观测器

### 四、Simulink 工程结构
- 顶层模型：`Sim_environment.slx`
![Pasted image 20261113141137.png](/img/user/images/Pasted%20image%2020261113141137.png)

Sim_environment.slx![Pasted image 20261113133704.png](/img/user/images/Pasted%20image%2020261113133704.png)
这里Pos_spd_control和Tq_control_CLA均为模型引用，在modules里，和Motion_Drive_Library相关是库链接

- 子模型：`Pos_spd_control`、`Tq_control` 各负责什么
- CLA 模块：哪些算法跑在 CLA 上
	Tq_control



### 五、参数与初始化
- 电机参数：Rs、Ld、Lq、极对数、磁链
- 控制参数：PI 系数、采样周期、PWM 频率
- `USER_MOTOR` 定义在哪里
- `Init_mc_cla_motor_ident` 初始化了哪些变量
- `Init_all` 的调用顺序

### 六、嵌入式映射
- ADC 对应哪些通道
- ePWM 如何输出
- 编码器接 eQEP 还是其他接口
- CLA 承担哪些任务
- CPU 主循环负责哪些任务
- 中断触发源是什么

### 七、运行流程
- 上电后先执行哪些初始化
- 进入控制循环前有哪些条件
- 每个控制周期依次做什么
- 外环多久更新一次
- 故障时如何进入保护状态

### 八、保护与限制
- 过流、过压、欠压、过温
- 电压限幅：`mc_cla_vol_lim`
- PWM 占空比限幅
- 电流限幅
- 堵转、失步、参数异常处理

### 九、调试验证
- 开环能否正常发波
- 电流环能否跟踪 Id/Iq
- 速度环能否稳定调速
- 位置环定位精度如何
- 观测器角度是否准确
- 参数辨识是否通过


输入输出在哪里 各环在哪调 转速反馈曲线等是怎么样的