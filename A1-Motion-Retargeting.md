## 1. 数据准备
四足的原始动捕数据使用了[AI4Animation](https://github.com/sebastianstarke/AI4Animation/tree/master/AI4Animation/SIGGRAPH_2018)提供的数据，原始动捕数据为bvh格式，需要在windows下安装motion builder，然后将其导出为fbx格式（导出时注意fpx的设置需要和原始fpx一致）。另外需要注意，AI4Animation中的数据除了第一帧外，其余帧均重复一次。原始的动捕数据如下图所示（27个joint，对应大概76个DOF）：
<p align="center">
  <img width="33%" src="https://github.com/inspirai/MetalHead/blob/main/images/p2_1.png" />
  <img width="33%" src="https://github.com/inspirai/MetalHead/blob/main/images/p2_2.png" />
</p>

AMP现有的motion retargeting代码主要是利用四元数对joint位置、类型(3D ball -> 1D revolute)、比例等进行变换，当source model和target model比较接近时采用该方法比较方便。然而，a1只有12个DOF，如下图所示，并且后腿膝关节的转向和source mode不一致，相对于source mode来说差异太大（结构和关节定义），因此，这里使用key points+IK的方法进行motion retargeting，其中key points包含四个足端以及一个root joint。

<p align="center">
  <img width="33%" src="https://github.com/inspirai/MetalHead/blob/main/images/p2_3.png" />
</p>


首先将a1的urdf模型导出为xml格式，方便后续t-pose生成，导出流程参考[Motion Retargetting](https://github.com/inspirai/MetalHead/wiki/Motion-Retargeting)。生成的xml文件中，原urdf中type为fixed的关节会被忽略掉，因此需要手动添加上去，在xml中需要注意修改以下部分（可参考humanoid amp模型）：
  1. 在`<worldbody>`下手动添加`root link`，例如：`<body name="trunk" pos="0 0 0.5">`以及相应joint例如：`<freejoint name="root"/>`
  2. 手动添加`foot link`，例如：`<body name="FR_foot" pos="0 0 -0.2">...</body>`（不设置joint）
  3. 检查xml中mass和inertial的设置（>0）

a1生成的target t-pose如下：

<p align="center">
  <img width="33%" src="https://github.com/inspirai/MetalHead/blob/main/images/p2_4.png" />
</p>

接下来需要生成source t-pose。一个比较 麻烦的地方是，导入的source model所生成的zero pose（所有关节转角为0）的姿势很奇怪，如下图所示：

<p align="center">
  <img width="33%" src="https://github.com/inspirai/MetalHead/blob/main/images/p2_5.png" />
</p>

因此需要手动调整这个姿势到一个大致的t-pose上，主要是利用四元数对zero_pose.local_rotation进行旋转变换，需要注意不要把前腿和后腿放反。调整后的t-pose如下图所示。
<p align="center">
  <img width="33%" src="https://github.com/inspirai/MetalHead/blob/main/images/p2_6.png" />
</p>

## 2. Motion retargeting

motion retargeting的大致思路是：首先根据source t-pose和target t-pose，将source model按比例缩放到a1尺寸，然后提取motion capture的key points的运动序列，接着利用a1的逆运动学模型，根据world frame下root的translation、rotation以及四个foot end的translation计算得到joint的角度值，再将其转换为四元数，构建出新的motion片段。

### 2.1 尺寸缩放

在进行尺寸缩放时，首先需要注意由于在生成source t-pose时对root的local rotation进行了旋转，旋转后的模型x轴向上。根据source t-pose和target t-pose的global_translation，可以计算出四足的大致长宽高，根据两组长宽高可以计算分别在x, y, z轴上的缩放比。然后将缩放比与local_translation各维度相乘可以得到缩放后的模型。
需要注意，在对skeleton进行等比例缩放的时候，由于其local translation的关系如图1.4左图所示，LeftFoot_End和RightFoot_End的坐标系发生了转动，因此需要对这两个joint单独进行缩放（缩放比对应的维度不同），不然缩放后的姿势不正确。缩放后的模型如下所示：
<p align="center">
  <img width="33%" src="https://github.com/inspirai/MetalHead/blob/main/images/p2_7.png" />
</p>

### 2.2 key points提取

根据source_motion.global_transformation  # shape:(len, 7)，提取Hips、LeftHand_End、RightHand_End、RightHand_End以及RightFoot_End的global translation，另外Hips的global rotation需要从四元数转为欧拉角(默认顺序xyz)。需要对提取到的欧拉角进行变换，使之符合当前的坐标系定义，并约束到[-pi, pi]之间：
<p align="center">
  <img width="33%" src="https://github.com/inspirai/MetalHead/blob/main/images/p2_8.png" />
  <img width="33%" src="https://github.com/inspirai/MetalHead/blob/main/images/p2_9.png" />
</p>

### 2.3 Inverse Kinematics

根据四足机器人的结构，可以利用标准D-H建模法构建其顺向运动学矩阵，然后进一步求解得到逆向运动学公式，相关背景以及求解过程可以参考该课程[机器人运动学](https://www.bilibili.com/video/BV1v4411H7ez)。这里直接给出逆运动学求解结果：
$$\theta_{1}=\arctan 2\left(x, \sqrt{1-x^{2}}\right)+\arctan 2\left(p_{y}, p_{x}\right), x=\frac{l_{1}}{\sqrt{p_{x}^{2}+p_{y}^{2}}}$$
$$\theta_{2}=\arctan 2\left(m, \sqrt{1-m^{2}}\right)-\arctan 2\left(r, p_{z}\right)$$
$$m=\frac{n}{\sqrt{p_{z}^{2}+r^{2}}}, n=\frac{p_{z}^{2}+r^{2}+l_{2}^{2}-l_{3}^{2}}{2 l_{2}}$$
$$\theta_{3}=\arctan 2\left(\sqrt{1-k^{2}}, k\right), k=\frac{r^{2}+p_{z}^{2}-l_{2}^{2}-l_{3}^{2}}{2 l_{2} l_{3}}$$
其中，
$l_{1}, l_{2}, l_{3}$分别为髋、大腿、小腿link的长度，
$p_{x}, p_{y}, p_{z}$是足端在hip坐标系下的坐标。

假设世界坐标系为W，root坐标系为A，hip坐标系为B，足端坐标系为C。在已知足端在W系下的坐标为
${}^{W}P_{C}$，根据root在W系下的坐标以及转角，可以得到从W到A的变换矩阵
${}_{W}^{A}T$
，根据B系相对于A系的位置以及转角，可以得到从A系到B系的变换矩阵
${}_{A}^{B}T$，那么，C系在B系下的坐标可以由下式计算得到：

$${}^{B}P_{C}={}_{A}^{B}T{}_{W}^{A}T{}^{W}P_{C}$$

另外，souce的root和a1的root设置不一致，souce在身体与尾巴连接处，a1在机身质心位置，需要对source motion中的root位置进行平移变换。

接着，根据转轴方向，将求解得到各关节的转角值转换为四元数。将足端位置放置在离地面大约0.02的高度，防止训练时与地面碰撞。根据更新得到的target_tpose.skeleton_tree、local_rotation以及root_translation，最终可以得到target motion（在global_rotation和local_rotation中，root的rotation是一样的，另外，global_root_translation 在source_motion.root_translation改变后自动更新）。

[motion retargeting video](https://github.com/inspirai/MetalHead/blob/main/images/motion_retargetting_a1_0_1000.webm)
### 2.4 进一步微调

motion retargeting结束后有两点需要进一步调整的工作：
  1. 在计算运动学逆解时，一些情况下会出现nan值，一个主要的原因是缩放后的source motion中，足端到hip的直线距离大于a1模型腿能够伸展的最大距离（因为source模型中每条腿的关节更多，伸展性更好）因此会出现不存在逆解的情况，目前的做法是对这个距离进行clip操作（存在更好的做法）。
  2. 另外，可以看到视频中a1的重心有点向前倾，在retargeting结束后还需要对其姿势进行微调（变换矩阵改变root位置）。