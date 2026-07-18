# 运动补偿之误差分析

在实际数据采样过程中，由于飞行平台的运动，距离向和方位向的采样并不理想。回波数据与成像算法的建模之间存在误差，从而导致图像失配，这就是平台运动带来的误差。

## 一、平台运动建模

飞行平台可以建模为刚体运动，共有 6 个自由度。以飞行方向、垂直方向和高度方向构成正交坐标系，分别定义三个轴向上的平动和转动。

![飞行平台的平动](https://ghproxy.net/https://raw.githubusercontent.com/QwerRobin/zhihu-motion-compensation/main/assets/image1.png)

*图 1　飞行平台的平动*

![飞行平台的滚动](https://ghproxy.net/https://raw.githubusercontent.com/QwerRobin/zhihu-motion-compensation/main/assets/image2.png)

*图 2　飞行平台的滚动*

| 轴向 | 转动 |
| --- | --- |
| forward | roll |
| cross | pitch |
| height | yaw |

### 1.1 滚动带来的影响

沿着 forward 轴滚动称为横滚（roll），会影响距离向的幅度。

沿着 cross 轴滚动称为俯仰（pitch），影响的情况没想好。

沿着 height 轴滚动称为偏航（yaw），会改变雷达的斜视角，带来方位向多普勒中心的改变。

### 1.2 平动带来的影响

#### 1.2.1 回波信号模型

$$
\begin{aligned}
S(\tau,\eta)={}&A\,w_a(\eta-\eta_c)
\underbrace{\exp\left(-j\frac{4\pi R(\eta)}{\lambda}\right)}_{(1)} \\
&\cdot\underbrace{
w_r\left(\tau-\frac{2R(\eta)}{c}\right)
\exp\left[j\pi K_r\left(\tau-\frac{2R(\eta)}{c}\right)^2\right]
}_{(2)} .
\end{aligned}
$$

其中，$w_r$ 和 $w_a$ 受到滚动影响。方位向相位项（1）

$$
\exp\left[-j\frac{4\pi R(\eta)}{\lambda}\right]
$$

由斜距影响，会导致方位向散焦。距离压缩后的位置（2）也由斜距影响，会产生距离徙动误差。

由此可见，运动补偿（MOCO）的关注点在斜距误差上。斜距误差会影响方位向聚焦和距离徙动校正。

#### 1.2.2 斜距误差模型

分析平动带来的影响时，设理想航迹为 $\vec{r}_0(\eta)$，实际航迹为 $\vec{r}(\eta)$，且

$$
\vec{r}(\eta)=\vec{r}_0(\eta)+\Delta\vec{r}(\eta).
$$

点目标位置为 $\vec{p}=(x,y,z)$。由斜距模型

$$
R=\left\lvert\vec{r}(\eta)-\vec{p}\right\rvert,
$$

可得斜距误差

$$
\begin{aligned}
\Delta R
&=\left\lvert\vec{r}(\eta)-\vec{p}\right\rvert
-\left\lvert\vec{r}_0(\eta)-\vec{p}\right\rvert \\
&=\left\lvert\vec{r}_0(\eta)+\Delta\vec{r}(\eta)-\vec{p}\right\rvert
-\left\lvert\vec{r}_0(\eta)-\vec{p}\right\rvert \\
&\approx \Delta\vec{r}(\eta)\cdot
\frac{\vec{r}_0(\eta)-\vec{p}}
{\left\lvert\vec{r}_0(\eta)-\vec{p}\right\rvert}.
\end{aligned}
$$

可以看出，斜距误差 $\Delta R$ 主要由理想航迹的视线方向（LOS）决定。其次，当 along-track 方向的速度发生变化时，$\Delta R$ 也会受到影响。因此，分析 $\Delta R$ 时，可以分别沿 along-track 和 LOS 两个方向进行。

#### 1.2.3 Along-track 方向速度非理想的影响

##### 匀速

当平台速度为 $V+\Delta V$ 时，其中 $V$ 为理想速度，斜距为

$$
\begin{aligned}
R(\eta)
&=\left\{[(V+\Delta V)\eta]^2+R_0^2\right\}^{1/2} \\
&\approx R_0+\frac{\tfrac{1}{2}(V+\Delta V)^2}{R_0}\eta^2 \\
&=R_0\left[1+\frac{1}{2}
\left(\frac{(V+\Delta V)\eta}{R_0}\right)^2\right].
\end{aligned}
$$

方位向相位为

$$
\phi=\exp\left(-j\frac{4\pi R(\eta)}{\lambda}\right).
$$

由此带来的误差为

$$
\begin{aligned}
\Delta\phi
&=\frac{1}{2}R_0\left[
\left(\frac{V\eta}{R(\eta)}\right)^2-
\left(\frac{(V+\Delta V)\eta}{R(\eta)}\right)^2
\right] \\
&\approx \frac{V\,\Delta V\,\eta^2}{R_0}.
\end{aligned}
$$

这是关于 $\eta$ 的二次相位误差。

##### 匀加速度

当平台速度为 $V+a\eta$ 时，其中 $V$ 为理想速度，斜距为

$$
\begin{aligned}
R(\eta)
&=\left\{\left[\left(V+\frac{1}{2}a\eta\right)\eta\right]^2+R_0^2\right\}^{1/2} \\
&\approx R_0+\frac{\tfrac{1}{2}\left(V+\tfrac{1}{2}a\eta\right)^2}{R_0}\eta^2 \\
&=R_0\left[1+\frac{1}{2}
\left(\frac{(V+\tfrac{1}{2}a\eta)\eta}{R_0}\right)^2\right].
\end{aligned}
$$

由此带来的方位向相位误差为

$$
\begin{aligned}
\Delta\phi
&=\frac{1}{2}R_0\left[
\left(\frac{V\eta}{R(\eta)}\right)^2-
\left(\frac{(V+\tfrac{1}{2}a\eta)\eta}{R(\eta)}\right)^2
\right] \\
&\approx \frac{aV\eta^3}{2R_0}.
\end{aligned}
$$

这是关于 $\eta$ 的三次相位误差。

#### 1.2.4 LOS 非理想速度的影响

##### 匀速

当平台的 LOS 速度为 $V_L$ 时，斜距误差为

$$
\Delta R(\eta)=V_L\eta.
$$

由此带来的方位向相位误差为

$$
\Delta\phi=\frac{4\pi V_L\eta}{\lambda}.
$$

这是关于 $\eta$ 的一次相位误差。

##### 匀加速度

当平台的 LOS 速度为 $a\eta$ 时，斜距误差为

$$
\Delta R(\eta)=\frac{1}{2}a\eta^2.
$$

由此带来的方位向相位误差为

$$
\Delta\phi=\frac{2\pi a\eta^2}{\lambda}.
$$

这是关于 $\eta$ 的二次相位误差。

#### 1.2.5 不同幂次相位误差对 LFM 信号匹配滤波的影响

##### 一次相位误差

一次相位误差会使压缩后冲激响应的位置发生偏移，同时也会影响峰值。

![LFM 信号的一次相位误差曲线](https://ghproxy.net/https://raw.githubusercontent.com/QwerRobin/zhihu-motion-compensation/main/assets/image29.png)

*图 3　LFM 信号的一次相位误差曲线*

![一次相位误差下的整体匹配滤波压缩结果](https://ghproxy.net/https://raw.githubusercontent.com/QwerRobin/zhihu-motion-compensation/main/assets/image30.png)

*图 4　一次相位误差下的整体匹配滤波压缩结果*

##### 二次相位误差

二次相位误差会导致主瓣展宽，使图像散焦。

![LFM 信号的二次相位误差曲线](https://ghproxy.net/https://raw.githubusercontent.com/QwerRobin/zhihu-motion-compensation/main/assets/image31.png)

*图 5　LFM 信号的二次相位误差曲线*

![二次相位误差下的整体匹配滤波压缩结果](https://ghproxy.net/https://raw.githubusercontent.com/QwerRobin/zhihu-motion-compensation/main/assets/image32.png)

*图 6　二次相位误差下的整体匹配滤波压缩结果*

##### 三次相位误差

三次相位误差会导致压缩后的峰值偏移，并使旁瓣不对称。

![LFM 信号的三次相位误差曲线](https://ghproxy.net/https://raw.githubusercontent.com/QwerRobin/zhihu-motion-compensation/main/assets/image33.png)

*图 7　LFM 信号的三次相位误差曲线*

![三次相位误差下的整体匹配滤波压缩结果](https://ghproxy.net/https://raw.githubusercontent.com/QwerRobin/zhihu-motion-compensation/main/assets/image34.png)

*图 8　三次相位误差下的整体匹配滤波压缩结果*

## 二、运动对采样的影响

### 2.1 Along-track 运动误差

Along-track 方向的运动误差会使每次发射、接收信号时的位置偏离均匀采样位置，导致相邻两次发射信号之间的距离差不相等。

![Along-track 运动误差对方位向采样的影响](https://ghproxy.net/https://raw.githubusercontent.com/QwerRobin/zhihu-motion-compensation/main/assets/image35.png)

*图 9　Along-track 运动误差对方位向采样的影响*

### 2.2 LOS 运动误差

LOS 方向的运动误差会使目标与平台之间的距离偏离理想距离，从而偏离理想的距离徙动轨迹，造成距离徙动误差。

![LOS 运动误差对距离徙动轨迹的影响](https://ghproxy.net/https://raw.githubusercontent.com/QwerRobin/zhihu-motion-compensation/main/assets/image36.png)

*图 10　LOS 运动误差对距离徙动轨迹的影响*

## 三、运动误差的空变性

平动误差会影响斜距误差。对于每一个点目标，其斜距误差都是一条关于慢时间 $\eta$ 的曲线。每一个点目标 $(x_{az},R_0)$ 都对应一条曲线。因此，对于面目标来说，

$$
\Delta R(\eta;x_{az},R_0)
$$

是一个三元函数，这种特性称为运动误差的空变性。

![真实轨迹与理想轨迹](https://ghproxy.net/https://raw.githubusercontent.com/QwerRobin/zhihu-motion-compensation/main/assets/image39.png)

*图 11　真实轨迹与理想轨迹*

### 3.1 固定慢时间 $\eta$

对于固定的慢时间，运动误差对成像平面上每一个点目标造成的斜距误差都不相同。

![固定慢时间下不同点目标的斜距误差](https://ghproxy.net/https://raw.githubusercontent.com/QwerRobin/zhihu-motion-compensation/main/assets/image40.png)

*图 12　固定慢时间下不同点目标的斜距误差*

### 3.2 固定目标的方位位置 $x_{az}$

在固定方位位置上，选择具有不同最短斜距的采样点。在合成孔径时间内，斜距误差随时间 $\eta$ 和最短斜距 $R_0$ 变化。

![固定目标方位位置](https://ghproxy.net/https://raw.githubusercontent.com/QwerRobin/zhihu-motion-compensation/main/assets/image43.png)

*图 13　固定目标方位位置*

### 3.3 固定目标的最短斜距 $R_0$

选择具有相同最短斜距、不同方位位置的点目标。在合成孔径时间内，斜距误差随时间 $\eta$ 和方位位置 $x_{az}$ 变化。

![固定目标最短斜距](https://ghproxy.net/https://raw.githubusercontent.com/QwerRobin/zhihu-motion-compensation/main/assets/image44.png)

*图 14　固定目标最短斜距*
