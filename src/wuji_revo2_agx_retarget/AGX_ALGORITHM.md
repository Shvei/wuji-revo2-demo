# 算法与实现

## 处理流程

```mermaid
flowchart TD
  A[WebXR / UDEGlove 最新采样] --> B[Adapter：21 点、米制、源时间戳]
  B --> C{追踪是否有效}
  C -->|丢失| D[清除状态与输出历史]
  C -->|有效| E[估计掌面坐标并构建本帧目标]
  E --> F{是否存在历史状态}
  F -->|首次 / 恢复| G[q-method 旋转配准与骨端位置拟合]
  F -->|连续帧| H[OU 预测关节位置与速度]
  G --> I[构建五类残差与解析 Jacobian]
  H --> I
  I --> J[代入条件最优速度，缩减优化变量]
  J --> K[阻尼 GN + ProxQP / Dogbox]
  K --> L[恢复完整状态并保存运动历史]
  L --> M[输出软死区与拟合误差]
  M --> N[SDK 位置 / 时间、Viser、录制]
  L -.->|下一帧| H
```

每只手使用独立的 `Retargeter`。一次 `step(frame)` 求解当前帧的关节状态，历史通过上一帧状态进入时间先验。当前模型的维度为：

| 模型 | 独立关节 $n$ | 完整状态 $2n+6$ | 实际优化变量 $n+6$ | 残差行数 $69+2n$ |
| --- | ---: | ---: | ---: | ---: |
| Revo2 | 6 | 18 | 12 | 81 |
| Wuji Hand | 20 | 46 | 26 | 109 |

## 数据、符号与坐标

### 输入约定

`HandInput` 使用 21 个关键点：腕部为索引 0；随后为拇指 CMC/MCP/IP/TIP，以及食指、中指、无名指、小指的 MCP/PIP/DIP/TIP。WebXR 从 25 个关节选择其中 21 个；UDEGlove Pose 按关节名称建立对应关系。

位置使用米，四元数使用 `xyzw`，时间戳使用源设备的秒数。可选速度使用 m/s。在线几何任务根据位置计算掌面和末节方向；四元数与输入速度保留在统一接口中。`frame_id` 记录坐标名称，转换由输入适配器执行。

实时入口处理最新采样。源时间计算 $\Delta t=t_t-t_{t-1}$，本机 monotonic 时间判断输入是否过期；WebXR 通过时钟同步估计传输期间的采样年龄。重复时间帧在输入层丢弃，新会话、时间回退或追踪超时会触发历史重置。默认追踪超时为 0.25 s。

### 符号表

全部向量按列向量书写；源码中的批量点数组按行存储，因此矩阵乘法使用相应转置。

| 符号 | 维度 / 单位 | 含义 |
| --- | --- | --- |
| $p_k^H$ | $3$，m | 输入关键点；$p_0^H$ 始终表示腕部 |
| $p_k^R(q)$ | $3$，m | 对应机器人关键点的 FK 位置 |
| $F_t,B$ | $3\times3$ | 人手掌面基、机器人掌面基；列向量分别表达在输入、URDF 根部坐标中 |
| $b,s$ | $3$，m；正标量 | 机器人腕部位置、输入长度比例 |
| $p_k^*$ | $3$，m | 转换至 URDF 根部坐标的输入目标 |
| $i,j$ | 索引 | $i=0,\ldots,4$ 为五指，$i=0$ 为拇指；$j=1,\ldots,4$ 为其余四指 |
| $h_i,t_i$ | $3$，m | 第 $i$ 指的输入指尖、转换后的指尖目标 |
| $f_i(q),g_i(q)$ | $3$，m | 机器人 TIP、DIP/IP 的 FK 位置 |
| $d_i(q),d_i^H,d_i^0$ | $3$，单位向量 | 机器人末节方向、目标末节方向、固定坐标图参考方向 |
| $q,v$ | $n$，rad、rad/s | 当前手型的独立关节位置、潜在关节速度 |
| $\eta=(\rho,\phi)$ | $6$，m、rad | 腕部局部平移参数、旋转向量 |
| $C_t,\bar W_t,W_t$ | $SE(3)$ | 腕部修正、观测腕部位姿、修正后的腕部位姿 |
| $\Delta t,\tau$ | s | 相邻有效帧间隔、OU 速度衰减时间 |
| $\Sigma,L$ | 按任务确定 | 协方差、满足 $L^TL=\Sigma^{-1}$ 的平方根信息矩阵 |
| $[a]_\times$ | $3\times3$ | 叉乘矩阵，$[a]_\times b=a\times b$ |

### 掌面坐标与目标转换

`estimate_coord()` 取 $k\in\{0,5,13,17\}$ 的腕部、食指 MCP、无名指 MCP、小指 MCP，形成去质心矩阵

$$
A_{k,:}=(p_k^H-\bar p)^T,\qquad A=U\Sigma_A V^T.
$$

最小奇异值对应的右奇异向量给出掌面法向 $x$。将腕部到中指 MCP 的向量投影到掌面，构造

$$
z=\frac{(I-xx^T)(p_9^H-p_0^H)}{\|(I-xx^T)(p_9^H-p_0^H)\|},\qquad
y=z\times x,\qquad F_t=[x\ y\ z].
$$

实现要求 $y^T[s_{side}(p_5^H-p_{13}^H)]\ge0$；右手 $s_{side}=1$，左手 $s_{side}=-1$。符号不满足时同时翻转 $x,y$。平面拟合使用质心，坐标原点取腕部 $p_0^H$。

机器人基 $B$ 在加载配置时确定：读取 `preprocess.basis_rotation`，或在 URDF 中立配置下按相同几何规则估计。Revo2 使用配置中的固定 PIP 原点作为掌面参考点。`input_rotation` 以 extrinsic xyz 欧拉角、度为单位左乘该基。

每帧转换全部关键点：

$$
p_k^*=b+sBF_t^T(p_k^H-p_0^H),\qquad
h_i=p_{4i+4}^H,\quad t_i=p_{4i+4}^*.
$$

`set_frame()` 每帧计算一次 $F_t$、目标位置、方向、sigmoid 权重和运动矩阵，求解期间保持这些量固定。

## 运动学、约束与初始化

### 独立关节与 FK

Pinocchio 处理 URDF 的 mimic 关系。对于 $q_m=\alpha q_j+\beta$，模型把 mimic 的位置和速度范围换算到独立关节 $q_j$，与其原有范围取交集。FK 的位置 Jacobian 已包含这些耦合关系。

位置 Jacobian 为 $J_k=\partial p_k^R/\partial q\in\mathbb R^{3\times n}$，由 `LOCAL_WORLD_ALIGNED` Jacobian 的平移部分取得，表达在 URDF 根部坐标中。在线状态的范围为

$$
q_{min}\le q\le q_{max},\qquad |v|\le v_{max},\qquad
\rho\in\mathbb R^3,\qquad |\phi_a|\le\frac{0.99\pi}{\sqrt3}.
$$

旋转参数的范围保证 $\|\phi\|<\pi$。速度界限作用于状态 $v$；最终输出的差分速度通过相邻输出计算。

### q-method 与骨端位置拟合

首次追踪和追踪恢复时，`QMethodInitializer` 使用配置中全部可用骨端对应点。默认参考配置 $q_0$ 为有限关节范围的中点，也可通过 `initial_q` 或 `initializer.reference_q` 指定。

对每个对应点定义 $a_k=p_k^R(q_0)-b$、$c_k=s(p_k^H-p_0^H)$，求解

$$
R_0=\arg\min_{R\in SO(3)}\sum_k\|a_k-Rc_k\|^2.
$$

展开平方后，与 $R$ 有关的部分为 $-2\sum_k a_k^TRc_k$。令 $M=\sum_k c_ka_k^T$、$\sigma=\operatorname{tr}M$、$z=(M_{23}-M_{32},M_{31}-M_{13},M_{12}-M_{21})^T$，则 Davenport 矩阵为

$$
K=\begin{bmatrix}\sigma&z^T\\z&M+M^T-\sigma I\end{bmatrix}.
$$

目标等价于在单位四元数 $\chi=(w,x,y,z)^T$ 上最大化 $\chi^TK\chi$；最大特征值对应的单位特征向量给出 $R_0$。源码调用 `quaternion.optimal_alignment_in_Euclidean_metric(a,c)`。这里的对应量是腕部中心化的实际骨端位置。

固定 $R_0$ 后，拟合有界关节初值：

$$
q_{init}=\arg\min_{q_{min}\le q\le q_{max}}\frac12\left[
\sum_k\frac{\|p_k^R(q)-(b+R_0c_k)\|^2}{\sigma_{init}^2}
+\lambda_{init}\|q-q_0\|^2\right].
$$

初始化与在线阶段使用同一个后端类型，采用各自预算。$q_{init}$ 用作当前帧关节初值，腕部修正从零开始；连续帧使用运动预测的 $\hat q$ 和上一帧 $\eta$。在线几何目标始终由本帧 $F_t$ 与固定 $B$ 构建。

## 五类残差

完整状态为 $x=[q,v,\rho,\phi]\in\mathbb R^{2n+6}$。按源码的零起点、左闭右开行号排列：

| 类别 | 行范围 | 维度 | 依赖变量 | 空间与代价 |
| --- | --- | ---: | --- | --- |
| 形状与捏合 $r_{SP}$ | $[0,27)$ | 27 | $q$ | 任务空间位置，分块 Huber |
| 末节方向 $r_D$ | $[27,42)$ | 15 | $q$ | 任务空间方向，分块 Huber |
| 腕部先验 $r_W$ | $[42,54)$ | 12 | $\eta$ | 腕部位姿，二次代价 |
| 关节运动 $r_z$ | $[54,54+2n)$ | $2n$ | $q,v$ | 关节状态空间，二次代价 |
| 运动一致性 $r_g$ | $[54+2n,69+2n)$ | 15 | $q,\eta$ | 输入坐标中的指尖运动，二次代价 |

求解器接收已白化、已鲁棒化的残差 $\tilde r$，统一最小化 $E(x)=\frac12\|\tilde r(x)\|^2$。历史状态在本帧求解期间固定。

### 白化与分块 Huber

配置中的标准差先组成 $\Sigma=\operatorname{diag}(\sigma^2)$，再计算 $L=\operatorname{chol}(\Sigma)^{-1}$。对误差 $e$，白化量为 $z=Le$，使 $\|z\|^2=e^T\Sigma^{-1}e$。

几何任务对每个三维向量整体应用 Huber。设 $u=z^Tz$、代价权重 $w$：

$$
h_\delta(u)=\begin{cases}u,&u\le\delta^2,\\2\delta\sqrt u-\delta^2,&u>\delta^2,\end{cases}
\qquad \tilde r=\sqrt w\,\alpha z,\quad
\alpha=\sqrt{h_\delta(u)/u}.
$$

$u=0$ 时取 $\alpha=1$，因此 $\|\tilde r\|^2=w h_\delta(u)$。鲁棒化的导数也进入 Jacobian：

$$
\tilde J=\sqrt w\left[\alpha I+
\frac{h_\delta'(u)-h_\delta(u)/u}{\alpha u}zz^T\right]LJ_e.
$$

二次区域内方括号为 $I$；外部 $h_\delta'(u)=\delta/\sqrt u$。`write_residual_block()` 实现该变换。sigmoid 只决定任务权重，Huber 阈值作用于白化后的误差。

### 形状与捏合：$r_{SP}$

两侧腕部都位于固定位置 $b$。形状项约束腕部至指尖的向量，四组捏合项约束拇指至其余指尖的向量：

$$
e_{S,i}=f_i(q)-t_i,\qquad
e_{P,j}=f_j(q)-f_0(q)-(t_j-t_0).
$$

激活距离使用原始输入的米制指尖间距，$D_j=\|h_j-h_0\|=\|t_j-t_0\|/s$：

$$
a_j=\operatorname{sigmoid}[-k(D_j-d_c)],\quad
w_{S,0}=1-\max_j a_j,\quad w_{S,j}=1-a_j.
$$

目标贡献为

$$
E_{SP}=\sum_{i=0}^4w_{S,i}h_\delta(\|e_{S,i}/\sigma_S\|^2)
+\sum_{j=1}^4a_jh_\delta(\|e_{P,j}/\sigma_P\|^2).
$$

近距离时增大拇指到对指的相对位置权重；远距离时增大各指尖相对腕部的位置权重。捏合目标直接采用 $t_j-t_0$。由于 $a_j$ 在迭代期间固定，原始 Jacobian 为 $J_{S,i}=J_{TIP,i}$、$J_{P,j}=J_{TIP,j}-J_{TIP,0}$。拇指参与全部四组捏合任务。

### 末节方向：$r_D$

每指使用归一化的末节骨段：

$$
d_i(q)=\frac{f_i(q)-g_i(q)}{\|f_i(q)-g_i(q)\|}.
$$

目标 $d_i^H$ 由转换后的 DIP/IP→TIP 计算。固定参考 $d_i^0$ 来自机器人关节范围中点的 FK。令 $c=d^{0T}d$、$p=d-cd^0$、$a=\|p\|$，球面对数为

$$
\theta=\operatorname{atan2}(a,c),\qquad
\ell_{d^0}(d)=\frac{\theta}{a}p,\qquad
e_{D,i}=\ell_{d_i^0}(d_i(q))-\ell_{d_i^0}(d_i^H).
$$

该三维向量位于 $d_i^0$ 的二维切平面中。$e_{D,i}/\sigma_D$ 经过分块 Huber；方向任务约束末节的两个方向自由度。

解析导数先经过骨段归一化：

$$
J_{d,i}=\frac{I-d_id_i^T}{\|f_i-g_i\|}(J_{TIP,i}-J_{DIP/IP,i}).
$$

在单位球面的切向变化上，令 $\gamma=\theta/a$、$\beta=(\gamma c-1)/a^2$，则

$$
J_{D,i}=\left[\gamma(I-d_i^0d_i^{0T})+\beta p\,d_i^{0T}\right]J_{d,i}.
$$

小角度使用级数避免除零。对跖方向是坐标图奇点；输入和模型末节长度必须非零。

### 腕部 SE(3) 先验：$r_W$

观测腕部位姿、局部修正和最终位姿定义为

$$
\bar W_t=\begin{bmatrix}F_t&p_0^H\\0&1\end{bmatrix},\quad
C_t=C(\eta_t)=\begin{bmatrix}R_c&\rho_t\\0&1\end{bmatrix},\quad
R_c=\operatorname{Exp}(\phi_t),\quad W_t=\bar W_tC_t.
$$

$\rho$ 是直接平移参数。SE(3) 对数的平移分量为 $J_l(\phi)^{-1}\rho$，其中 $J_l$ 为 SO(3) 左 Jacobian。Pinocchio 的六维顺序为平移、旋转。

观测先验限制修正幅度，时间先验限制相邻帧的修正变化：

$$
r_W=\begin{bmatrix}
L_W\operatorname{Log}(C_t)^\vee\\
L_{W,p}\operatorname{Log}(C_{t-1}^{-1}C_t)^\vee/\sqrt{\Delta t}
\end{bmatrix}.
$$

时间先验对应的切空间协方差按 $\Delta t$ 缩放。观测掌面逐帧更新，历史只保存局部修正 $C_{t-1}$。

优化器对 $\eta$ 做加法更新。其右平凡化局部导数为

$$
C(\eta+\delta\eta)\simeq C(\eta)\operatorname{Exp}((T_\eta\delta\eta)^\wedge),\qquad
T_\eta=\operatorname{diag}(R_c^T,J_r(\phi)).
$$

因此观测块的 Jacobian 为 $L_WJ_{log6}(C_t)T_\eta$，时间块将其中 $C_t$ 换为 $C_{t-1}^{-1}C_t$ 并乘以 $1/\sqrt{\Delta t}$。源码使用 `pin.Jexp3()` 和 `pin.Jlog6()` 完成链式求导。

### OU 关节运动先验：$r_z$

以下转移与协方差按单个独立关节书写，此处 $q,v$ 为标量。完整状态按位置、速度分组扩展。连续时间模型为

$$
dq=v\,dt,\qquad dv=-v\,dt/\tau+\sigma_a\,d\mathcal W,
\qquad A=\begin{bmatrix}0&1\\0&-1/\tau\end{bmatrix},\quad G=\begin{bmatrix}0\\1\end{bmatrix}.
$$

精确离散转移和过程协方差来自

$$
\Phi=e^{A\Delta t},\qquad
Q=\sigma_a^2\int_0^{\Delta t}e^{Au}GG^Te^{A^Tu}\,du.
$$

令 $a=1-e^{-\Delta t/\tau}$，得到

$$
\Phi=\begin{bmatrix}1&\tau a\\0&1-a\end{bmatrix},\quad
Q=\sigma_a^2\begin{bmatrix}
\tau^2[\Delta t-\tau a-\tfrac12\tau a^2]&\tfrac12\tau^2a^2\\
\tfrac12\tau^2a^2&\tfrac12\tau a(2-a)
\end{bmatrix}.
$$

预测为 $[\hat q,\hat v]^T=\Phi[q_{t-1},v_{t-1}]^T$，残差为

$$
r_z=L_Q\left(\begin{bmatrix}q_t\\v_t\end{bmatrix}
-\begin{bmatrix}\hat q\\\hat v\end{bmatrix}\right),\qquad L_Q^TL_Q=Q^{-1}.
$$

各关节的过程噪声独立；实现把所有位置排在前 $n$ 个分量，速度排在后 $n$ 个分量。小 $\Delta t/\tau$ 时，`damped_joint_process()` 用 `expm1` 和级数保持协方差数值精度。`acceleration_sigma` 的单位为 rad/s³ᐟ²。省略衰减时间时，配置采用白噪声加速度模型，$\Phi_{12}=\Delta t$、$\Phi_{22}=1$，且

$$
Q=\sigma_a^2\begin{bmatrix}\Delta t^3/3&\Delta t^2/2\\\Delta t^2/2&\Delta t\end{bmatrix}.
$$

### 相邻帧运动一致性：$r_g$

先将机器人指尖还原至输入坐标：

$$
z_i(q)=B^T(f_i(q)-b)/s,\quad
\hat h_{i,t}=p_0^H+F_t[R_cz_i(q)+\rho],\quad
e_{g,i,t}=\hat h_{i,t}-h_{i,t}.
$$

五个运动块为

$$
r_{g,i}=\frac{\sqrt{w_g}}{\sigma_g}
\frac{e_{g,i,t}-e_{g,i,t-1}}{\Delta t}.
$$

它约束输入坐标中的指尖拟合误差随时间的变化。$e_{g,i,t-1}$ 在上一帧提交时保存；本帧同时优化 $q,\eta$。这是腕部修正与手指关节之间的耦合任务，局部形状、捏合和方向任务的目标保持固定。

乘以白化和时间系数之前，当前误差的非零 Jacobian 为

$$
\frac{\partial e_g}{\partial q}=F_tR_cB^TJ_{TIP}/s,\quad
\frac{\partial e_g}{\partial\rho}=F_t,\quad
\frac{\partial e_g}{\partial\phi}=-F_tR_c[z_i]_\times J_r(\phi).
$$

## 速度消元与首帧处理

给定 $q$，其他任务与 $v$ 无关。对单个关节，运动先验可写成

$$
\|r_z\|^2=\frac{\delta q^2}{Q_{qq}}+
\frac{(\delta v-\kappa\delta q)^2}{Q_{vv}-Q_{vq}^2/Q_{qq}},\qquad
\delta q=q-\hat q,\quad\delta v=v-\hat v,\quad\kappa=Q_{vq}/Q_{qq}.
$$

因此，在关节速度范围内的条件最优解为

$$
v^*(q)=\operatorname{clip}(\hat v+\kappa(q-\hat q),-v_{max},v_{max}).
$$

`VelocityProjection` 将该解代入完整残差，优化变量缩减为 $u=[q,\eta]$。未饱和时 $\partial v^*/\partial q=\kappa$；饱和时取零。约化 Jacobian 为

$$
\bar r(u)=\tilde r(q,v^*(q),\eta),\qquad
\bar J_q=J_q+J_v\operatorname{diag}(\partial v^*/\partial q),\quad
\bar J_\eta=J_\eta.
$$

首帧的腕部时间块、关节位置过程块和运动一致性块为零。速度使用 $v/\sigma_{v,0}$ 初始先验，条件最优值为零。求解完成后恢复 $[q,v,\eta]$，保存关节状态、局部腕部修正和世界坐标中的指尖拟合误差。

## 非线性求解

### ProxQP 后端

在当前 $u$ 处线性化 $\bar r(u+\Delta u)\simeq\bar r+\bar J\Delta u$。令 $D_{jj}=\max(\|\bar J_{:,j}\|_2,1)$、$y=D\Delta u$，求解带阻尼的局部 QP：

$$
\min_y\frac12y^T[D^{-1}\bar J^T\bar JD^{-1}+\lambda I]y
+(D^{-1}\bar J^T\bar r)^Ty,\quad
D(u_{min}-u)\le y\le D(u_{max}-u).
$$

候选点由 $u_{trial}=u+D^{-1}y$ 得到。算法计算原始非线性代价下降量和无阻尼局部模型预测下降量：

$$
\Delta E=E(u)-E(u_{trial}),\quad
\Delta m=-\bar r^T\bar J\Delta u-\tfrac12\|\bar J\Delta u\|^2,\quad
\nu=\Delta E/\Delta m.
$$

当 $\Delta m>0$ 且 $\nu>0$ 时接纳候选。$\nu>0.75$ 时阻尼乘以 0.25；$\nu<0.25$ 或候选被拒绝时阻尼乘以 4。拒绝后复用当前 Jacobian 重解 QP，接纳后重新线性化。ProxQP 复用上一 QP 结果热启动。

停止条件包括投影梯度、相对代价下降、步长或 QP 尝试预算。代价和步长条件要求 $\nu>0.25$。速度消元的导数增益为 $\sqrt{1+\kappa^2}$，调用方据此缩放步长容差。

当前配置的在线 `max_iterations=19`、初始化 `max_iterations=9`，均计入被拒绝的 QP 尝试；`max_qp_iterations=60` 限制每个 QP 的内部迭代。预算耗尽返回最后接纳的状态与 `success=False`，调用方仍提交该状态。QP 失败、越界或非有限代价会抛出异常。

### Dogbox 后端

`DogboxOptimizer` 将相同约化残差和解析 Jacobian 交给 SciPy `least_squares(method="dogbox", tr_solver="exact", x_scale="jac")`。几何鲁棒化已在残差内部完成，外层使用 `loss="linear"`。固定变量先从优化变量中移除，结束后恢复。

`max_evaluations` 限制函数评估次数；当前在线预算为 20，初始化预算为 10。两个后端使用各自预算，目标函数和状态接口共用。

## 输出、误差与计时

### 关节输出与硬件映射

后端保存求解状态 $q_t,v_t,\eta_t$。输出软死区按独立关节逐分量计算

$$
q_t^{out}=\operatorname{clip}(q_{t-1}^{out},q_t-\epsilon,q_t+\epsilon),\qquad
\|q_t^{out}-q_t\|_\infty\le\epsilon.
$$

Revo2 默认 $\epsilon=0.15^\circ$，Wuji 默认零。首次有效求解通常直接输出 $q_t$；显式指定初始配置时，输出历史从该配置开始。追踪丢失后重新建立历史。后端关节状态用于下一帧运动预测，输出差分 $[q_t^{out}-q_{t-1}^{out}]/\Delta t$ 用于报告输出速度。

`Revo2Adapter` 按关节名称选择通道，按有效 URDF 端点映射为

$$
c_j=\operatorname{round}\left[\operatorname{clip}\left(
100\frac{q_j^{out}-q_{j,min}}{q_{j,max}-q_{j,min}},0,100\right)\right].
$$

SDK 顺序为 `thumb_tip / thumb_base / index_finger / middle_finger / ring_finger / pinky_finger`。`Revo2Output` 依次发送六通道位置与统一到达时间，默认到达时间为 40 ms，按 10 ms 量化。同一连接的相同整数目标跳过发送；输出重置或连接对象改变后重新发送。连接与使能由应用管理，SDK 反馈保留原始数值和各自时间戳。

### 拟合误差

`raw_fit` 在求解关节 $q_t$ 上计算，`output_fit` 在 $q_t^{out}$ 上计算。报告指标使用未加权几何量：

$$
E_{tip}=\sqrt{\tfrac15\sum_i\|e_{S,i}\|^2},\quad
E_{dir}=\sqrt{\tfrac15\sum_i\arccos^2(d_i^Td_i^H)},\quad
E_{pinch}=\sqrt{\tfrac14\sum_j\|e_{P,j}\|^2}.
$$

对应字段为 `tip_position_rms_m`、`tip_direction_rms_rad`、`pinch_rms_m`。方向报告值使用骨段夹角，优化方向残差使用固定球面坐标图。Viser 显示输入、关节目标 FK 和逐指误差；实机跟随误差需要设备测量与标定。

### 计时范围

| 字段 | 覆盖范围 |
| --- | --- |
| `initialization_ms` | 本帧 q-method 与骨端关节拟合；连续帧为零 |
| `elapsed_ms` / 输出中的 `solve_ms` | 在线求解、完整状态恢复与历史提交 |
| `pipeline_ms` | 一次 `Retargeter.step()`，包括初始化、目标构建、求解、输出处理和拟合指标 |
| `qp_ms` | ProxQP 初始化或更新及内部求解的累计时间 |

`Retargeter` 构造时完成 FK 缓冲区分配与 Numba kernel 编译；上述每帧计时从 `step()` 开始。网络接收、Viser 更新及硬件发送在其调用范围外。P50/P95 应使用同一设备、参数和持续有效帧区间统计。

## 参数与实现位置

参数读取自手型 YAML 与 `optimizer_params.yaml`。较小的标准差提高对应任务的影响，sigmoid 权重与 `motion_weight` 另行控制任务间的协调。

| 参数 | 当前值 | 含义 / 单位 |
| --- | --- | --- |
| `pair_sigma / shape_sigma / bone_sigma` | 0.0075 / 0.02 / 0.6 | 捏合 m、形状 m、方向 rad |
| `pinch.center_distance / slope` | 0.04 / 100 | 激活中心 m、斜率 m⁻¹ |
| `huber_delta` | 2 | 三维白化误差范数的阈值 |
| `wrist_sigma` | 平移 0.003；旋转 0.05 | m、rad，各三轴相同 |
| `wrist_process_sigma` | 平移 0.02；旋转 0.3 | m/√s、rad/√s，各三轴相同 |
| `acceleration_sigma / initial_velocity_sigma` | 500 / 3 | rad/s³ᐟ²、rad/s |
| `motion_sigma / motion_weight` | 0.7 / 0.1 | 指尖误差变化标准差 m/s、无量纲权重 |
| `motion.velocity_decay_s` | Revo2 0.02；Wuji 0.03 | OU 衰减时间 s |
| `initializer.position_sigma / smooth_weight` | 0.05 / 2.5 | 初始化位置尺度 m、关节正则权重 |

| 内容 | 实现 |
| --- | --- |
| 数据与结构化接口 | [types.py](agx_retargeting/types.py)、[adapter.py](agx_retargeting/adapter.py) |
| FK、mimic、掌面估计 | [core/hand_model.py](agx_retargeting/core/hand_model.py) |
| 初始化、逐帧流程、状态历史、输出死区 | [core/retargeter.py](agx_retargeting/core/retargeter.py) |
| 五类残差、解析导数、OU、速度消元 | [core/residual.py](agx_retargeting/core/residual.py) |
| QP、候选接纳、预算 | [opt/proxqp_optimizer.py](agx_retargeting/opt/proxqp_optimizer.py)、[opt/dogbox_optimizer.py](agx_retargeting/opt/dogbox_optimizer.py) |
| 输入转换与追踪生命周期 | [inputs/webXR/](agx_retargeting/inputs/webXR/)、[inputs/udeglove/](agx_retargeting/inputs/udeglove/) |
| 设备映射与发送 | [outputs/revo2.py](agx_retargeting/outputs/revo2.py) |
| Viser 与指尖误差 | [simulation/](agx_retargeting/simulation/) |

运行入口见 [README](README.md)。修改残差时，使用真实录制核对各块数值、解析 Jacobian 与中心差分；修改运动模型时，核对连续系统积分、离散协方差及速度条件最优解。
