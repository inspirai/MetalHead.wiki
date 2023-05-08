# 总体介绍
在AMP的训练过程中，我们首先需要得到agent的参考动作轨迹数据实现行为模仿，这个数据一般可从网上开源动捕数据库中下载（下面的例子以SFU的动捕数据库为例：[https://mocap.cs.sfu.ca/](https://mocap.cs.sfu.ca/)），然而，动捕数据和我们自己的模型之间存在link和joint的不同配置，因此，我们需要利用motion retargeting技术，将动捕数据的行为映射到我们自己的模型上（这个过程中包含大量手工操作，或许可以考虑end-to-end的video2motion学习）。
motion retargeting过程可分为以下几个阶段：
1. 加载动捕数据源文件，导出为npy文件; 
2. 分别导出原模型和目标模型的T-pose; 
3. 进行motion retargeting。具体过程可参考AMP的开源代码（这篇文章也是基于该代码讲解retargeting过程，在这基础上详细介绍了这里面涉及到的技术细节）：[https://github.com/Denys88/IsaacGymEnvs/tree/main/isaacgymenvs/tasks/amp/poselib](https://github.com/Denys88/IsaacGymEnvs/tree/main/isaacgymenvs/tasks/amp/poselib)
上述开源代码中几个关键的文件包括：fbx_importer.py、generate_amp_humanoid_tpose.py以及retarget_motion.py
若要对三维空间中物体的姿态进行旋转（改变朝向），常用的比较直观的方法是利用转角与旋转矩阵进行相应运算。这需要弄明白Fixed Angle与Euler Angle的区别以及相互转换关系 ，便于理解Gimbal Lock问题，这方面的资料网上应该比较多，这里不展开阐述。
利用旋转矩阵操作存在几点问题：
1. 旋转顺序不可交换，导致同样的旋转参数在不同的旋转顺序下得到的结果不一致; 
2. 存在Gimbal Lock（万向节锁死）的问题，对Gimbal Lock的理解可参考：https://krasjet.github.io/quaternion/bonus_gimbal_lock.pdf; 
3. 旋转矩阵运算过程中会涉及到3x3个元素的运算，然而我们实质上只是对3个自由度进行变换，这里面存在一些冗余的运算，不够简便。
因此在计算机动画仿真、图形学等诸多领域，一般用四元数运算表示空间中的三维旋转。同样，在motion retargeting过程也大量使用了四元数相关操作。
## 1. 加载动捕数据源文件，导出为npy文件
以0018_Catwalk001.fbx动捕数据为例，将.fbx文件到出为.npy文件，.fbx源文件：
暂时无法在飞书文档外展示此内容
这里要注意对导入的root（默认为Hips）进行旋转变换，以获得正确的姿势：
<p align="center">
  <img width="33%" src="https://github.com/inspirai/MetalHead/blob/main/images/p1_1.png" />
  <img width="33%" src="https://github.com/inspirai/MetalHead/blob/main/images/p1_2.png" />
</p>

另外，需要平移变换使得root的x-y坐标靠近原点，调整z坐标使得foot贴近地面。在显示界面上，按x键可暂停/播放动画，关键帧序号同时被打印出来，方便后续裁剪得到所需动捕片段。

## 2. 导出原模型和目标模型的T-pose
在导出目标模型的T-pose时，对于原模型，我们需要导出skeleton_tree中的zero_pose，并将机器人姿态与位置设置到目标初始状态。
对于目标模型，首先需要将SolidWorks导出的urdf文件转换为mjcf文件，这里用mujoco进行转换，mujoco的安装教程参考[mujoco安装](https://blog.csdn.net/jiangziben/article/details/124691995)。在原始的urdf文件中，需要添加<mujoco>标签，例子如下：
```
<robot name="darwin">
  <mujoco>
    <compiler meshdir="../mesh/darwin/" balanceinertia="true" discardvisual="false"/>
  </mujoco>
  <link name="MP_BODY">
    ...
</robot>
```
另外需要注意空link的mass和inertia需要添加，且值>=0。接着在mujoco安装目录bin文件夹下./simulate运行mujoco，将修改好的urdf文件拖入，即可看到模型。在界面左上角点击Save xml可导出为.xml文件。对于.xml文件，我们有两种处理方式，决定了后续动作空间以及从issac gym到unity的策略迁移方法：
1. 不对xml文件进行处理，仍然将球关节视作三个revolute joint的组合。这样需要在生产T-pose的时候单独对某个有mesh属性的link进行操作。接着，在AMP代码中，需要重新定义动作与关节之间的对应关系。训练结束后，将urdf导入unity，可以实现策略迁移。
2. 将xml中的revolute joint合并为ball joint。这样在motion retargeting和AMP代码中不用做过多的调参。训练结束后，如果unity能够导入xml，则可以方便地进行策略迁移，如果只能导入urdf，则需要将xml文件和urdf文件尽可能设置得一致。
无论是上述哪种方式，都需要手动对xml文件中的物理属性进行设置（参考已有的模型）。
## 3. motion retargeting
motion retargeting需要用到3个文件：source_motion、source_tpose以及target_tpose，经过位姿变换可以生成最终的target_motion。
主要包括以下几个步骤：
1. 根据target_tpose删除source_motion中多余的关节
2. 旋转source_tpose使之对齐target_tpose
3. 移动root坐标，使之对齐target_tpose的root，并缩放原模型到接近target_tpose的尺寸
4. 重构全局姿态
5. 基于3和4计算retargeting后的动作序列
6. 移动机器人使得foot贴近地面（留0.05的间隙）
7. 根据提前设置的关键帧区间，删减头尾片段
8. 将肘关节和膝关节降维到1D（原本是3D球关节，在DeepMimic没有这样的处理，AMP中应该做了优化，减小动作空间）
9. 导出target_motion文件