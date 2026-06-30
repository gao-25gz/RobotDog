# GAIT.py 动作步态函数
"""
包含trot,walk,jump,hands,roll等多个动作

"""


import padog
import IK
from math import pi,tan,sin



x1=0;x2=0;x3=0;x4=0;y1=0;y2=0;y3=0;y4=0
x11=0
x21=0
x31=0
x41=0
y11=0
y21=0
y31=0
y41=0

B = IK.IK(0, 0, 0,0,
                      0-60,0-60, 0-60, 0-60)

def trot(t,x_target,z_target,l,r): # 对角小跑（左前右后为一组，左后右前为一组运动）
    #l 左转0.0~1.0,值为0时为原地左转,值介于0到1之间时为左前运动，r 右转   
  global x1,x2,x3,x4,y1,y2,y3,y4
  Tf=0.5
  if t<Tf: # 前半周期
    phase_1_swing=padog.swing_curve_generate(t,Tf,x_target,z_target,0,0,0)
    phase_1_support=padog.support_curve_generate(0.5+t,Tf,x_target,0.5,0)
    x1=phase_1_swing[0] * l;x2=phase_1_support[0] * r;x3=phase_1_swing[0] * r;x4=phase_1_support[0] * l # 24腿支撑，13腿运动
    y1=phase_1_swing[1];y2=phase_1_support[1];y3=phase_1_swing[1];y4=phase_1_support[1] 
  if t>=Tf: # 后半周期
    phase_2_swing=padog.swing_curve_generate(t-0.5,Tf,x_target,z_target,0,0,0)
    phase_2_support=padog.support_curve_generate(t,Tf,x_target,0.5,0)
    x1=phase_2_support[0] * l;x2=phase_2_swing[0] * r;x3=phase_2_support[0]*r;x4=phase_2_swing[0]*l
    y1=phase_2_support[1];y2=phase_2_swing[1];y3=phase_2_support[1];y4=phase_2_swing[1]
  return x1,x2,x3,x4,y1,y2,y3,y4


def walk(t,x_target,z_target,l,r): # 三角步态，即三条腿支撑，一条腿摆动，依次循环
  global x1,x2,x3,x4,y1,y2,y3,y4
  Tf=0.5
  
  bc = 10
  if t<Tf:
      t=t+padog.state.speed/5
      phase_w_swing=padog.swing_curve_generate(t,Tf,x_target,z_target,0,0,0)
      x1=phase_w_swing[0]+bc*(t/0.5);x2=bc;x3=bc;x4=bc
      y1=phase_w_swing[1];y2=0;y3=0;y4=0

  if t>=Tf and t<2*Tf:
      t=t+padog.state.speed/5
      phase_w_swing=padog.swing_curve_generate(t-0.5,Tf,x_target,z_target,0,0,0)
      x1=x_target+bc;x2=phase_w_swing[0]+bc;x3=bc;x4=bc
      y1=0;y2=phase_w_swing[1];y3=0;y4=0
  
  if t>=2*Tf and t<3*Tf:
      t=t+padog.state.speed/5
      phase_w_swing=padog.swing_curve_generate(t-1,Tf,x_target,z_target,0,0,0)
    
      x1=x_target+bc;x2=x_target+bc;x3=phase_w_swing[0];x4=-bc
      y1=0;y2=0;y3=phase_w_swing[1];y4=0

  if t>=3*Tf and t<4*Tf:
      t=t+padog.state.speed/5
      phase_w_swing=padog.swing_curve_generate(t-1.5,Tf,x_target,z_target,0,0,0)
    
      x1=x_target+bc;x2=x_target+bc;x3=x_target;x4=phase_w_swing[0]
      y1=0;y2=0;y3=0;y4=0 # 这里y4为什么不等于phase_w_swing[1]??

  if t>=4*Tf:
    t=t+padog.state.speed/5
    phase_w_support=padog.support_curve_generate(t-1.5,Tf,x_target,0.5,0)
    
    x1=phase_w_support[0];x2=phase_w_support[0];x3=phase_w_support[0];x4=phase_w_support[0]
    y1=phase_w_support[1];y2=phase_w_support[1];y3=phase_w_support[1];y4=phase_w_support[1]
    
  return x1,x2,x3,x4,y1,y2,y3,y4

def jump(t):
    """
    跳跃步态函数
    参数:
        t: 当前时间在跳跃周期中的位置
        x_target: 向前跳跃的距离 (原地跳为0)
        z_target: 跳跃高度 (滞空时足端高度)
        forward: 是否向前跳 (True/False)
    """
    
    global x11, x21, x31, x41, y11, y21, y31, y41
    # 跳跃周期参数
    T_prepare = 0.85  # 准备阶段时间
    T_jump = 0.15     # 起跳阶段时间
    # 1. 准备阶段 (蓄力)
    if t < T_prepare:
        # 四条腿同时收起至身体下方
        phase = t / T_prepare
        x11 = 140
        x21 = 140
        x31 = 140
        x41 = 140
        y11 = 40
        y21 = 40
        y31 = 40
        y41 = 40
    if t >= T_prepare and t <= T_prepare + T_jump:
        phase = (t-T_prepare) / T_jump
        if phase <0.5:
            
            x11 = 100
            x21 = 100
            x31 = 100
            x41 = 100
            y11 = 80
            y21 = 80
            y31 = 80
            y41 = 80
        else:
            x11 = 140
            x21 = 140
            x31 = 140
            x41 = 140
            y11 = 40
            y21 = 40
            y31 = 40
            y41 = 40         

    return x11, x21, x31, x41, y11, y21, y31, y41

def hands(t,times=5):
    global x1, x2, x3, x4, y1, y2, y3, y4 ,B
    T1 = 0.2
    T2 = 0.2
    T3 = 0.6
    
    if t < T1:
        phase = t / T1
        
        x1 = -10 * phase
        x2 = 0
        x3 = 25 * phase
        x4 = 25 * phase
        y1 = (-1 * phase * phase + 2 * phase) * -7
        y2 = 0
        y3 = (-1 * phase * phase + 2 * phase) * 15
        y4 = (-1 * phase * phase + 2 * phase) * 15
        B = IK.IK(x1, x2, x3,x4,
                      y1-60,y2-60, y3-60, y4-60)
    elif t >= T1 and t < T1+T2:
        phase = (t-T1) / T2
        x1 = -10
        x2 = 50 * phase
        x3 = 25
        x4 = 25
        y1 = -7
        y2 = 35 * phase
        y3 = 15
        y4 = 15
        B = IK.ik(x1, x2, x3,x4,
                      y1-60,y2-60, y3-60, y4-60)
    elif t >= T1 +T2:
        phase = (t-T1-T2) / T3
        x1 = -10
        x2 = 85/2+sin(phase*times*2*pi)*10
        x3 = 25
        x4 = 25
        y1 = -7
        y2 = 37/2 +(sin(phase*times*2*pi)+0.4) *15
        y3 = 15
        y4 = 15
        B = IK.ik(x1, x2, x3,x4,
                      y1-60,y2-60, y3-60, y4-60)
        
    return B


def getdown(t):
    global x11, x21, x31, x41, y11, y21, y31, y41
    x11 = 60
    x21 = 60
    x31 = 230
    x41 = 230
    y11 = -50
    y21 = -50
    y31 = 120
    y41 = 120
        
    return x11, x21, x31, x41, y11, y21, y31, y41

def roll(t):
    global x11, x21, x31, x41, y11, y21, y31, y41
    T1 = 0.8
    T2 = 0.2
    if t <= T1:
        x11 = 125
        x21 = 125
        x31 = 50
        x41 = 50
        y11 = 50
        y21 = 50
        y31 = -5
        y41 = -5

    elif t > T1 and t <= T1+T2:
        x11 = 100
        x21 = 100
        x31 = 55
        x41 = 55
        y11 = 80
        y21 = 80
        y31 = 25
        y41 = 25

    return x11, x21, x31, x41, y11, y21, y31, y41

# 坐姿（从站立到坐下）
def sit(t):
    global x1, x2, x3, x4, y1, y2, y3, y4, B
    T1 = 0.2

    if t < T1:
        phase = t / T1

        x1 = -10 * phase
        x2 = 0
        x3 = 25 * phase
        x4 = 25 * phase
        y1 = (-1 * phase * phase + 2 * phase) * -7
        y2 = 0
        y3 = (-1 * phase * phase + 2 * phase) * 15
        y4 = (-1 * phase * phase + 2 * phase) * 15
        B = IK.ik(x1, x2, x3, x4,
                  y1 - 60, y2 - 60, y3 - 60, y4 - 60)
    elif t >= T1 :
        x1 = -10
        x2 = 0
        x3 = 25
        x4 = 25
        y1 = -7
        y2 = 0
        y3 = 15
        y4 = 15
        B = IK.ik(x1, x2, x3, x4,
                  y1 - 60, y2 - 60, y3 - 60, y4 - 60)

    return B

# 从坐下到站立
def stand(t):
    global x1, x2, x3, x4, y1, y2, y3, y4, B
    T1 = 0.2

    if t < T1:
        phase = t / T1

        x1 = -10 * (1-phase)
        x2 = 0
        x3 = 25 * (1-phase)
        x4 = 25 * (1-phase)
        y1 = (-1 * (1-phase) * (1-phase) + 2 * (1-phase)) * -7
        y2 = 0
        y3 = (-1 * (1-phase) * (1-phase) + 2 * (1-phase)) * 15
        y4 = (-1 * (1-phase) * (1-phase) + 2 * (1-phase)) * 15
        B = IK.ik(x1, x2, x3, x4,
                  y1 - 60, y2 - 60, y3 - 60, y4 - 60)
    elif t >= T1 :
        x1 = 0
        x2 = 0
        x3 = 0
        x4 = 0
        y1 = 0
        y2 = 0
        y3 = 0
        y4 = 0
        B = IK.ik(x1, x2, x3, x4,
                  y1 - 60, y2 - 60, y3 - 60, y4 - 60)

    return B

# 伸懒腰动作（站立 -> 下犬式 -> 上犬式 -> 站立）
def stretch(t):
    global x1, x2, x3, x4, y1, y2, y3, y4, B
    T1 = 0.4   # 第一阶段：站立 -> 下犬式
    T2 = 0.5   # 第二阶段：下犬式 -> 上犬式
    T3 = 0.4   # 第三阶段：上犬式 -> 站立

    # 定义各姿态的足端相对坐标（相对于站立时的原点）
    # 站立姿态
    stand_x1, stand_x2, stand_x3, stand_x4 = 0, 0, 0, 0
    stand_y1, stand_y2, stand_y3, stand_y4 = 0, 0, 0, 0

    # 下犬式
    down_x1, down_x2 = 30, 30      # 前腿向前伸展
    down_x3, down_x4 = -10, -10    # 后腿略微向后
    down_y1, down_y2 = -20, -20    # 前腿压低（y负）
    down_y3, down_y4 = 30, 30      # 后腿抬高（y正）

    # 上犬式
    up_x1, up_x2 = -10, -10        # 前腿略微向后
    up_x3, up_x4 = 30, 30          # 后腿向后蹬
    up_y1, up_y2 = 30, 30          # 前腿抬高
    up_y3, up_y4 = -20, -20        # 后腿压低

    if t < T1:
        phase = t / T1
        x1 = stand_x1 + (down_x1 - stand_x1) * phase
        x2 = stand_x2 + (down_x2 - stand_x2) * phase
        x3 = stand_x3 + (down_x3 - stand_x3) * phase
        x4 = stand_x4 + (down_x4 - stand_x4) * phase
        y1 = stand_y1 + (down_y1 - stand_y1) * phase
        y2 = stand_y2 + (down_y2 - stand_y2) * phase
        y3 = stand_y3 + (down_y3 - stand_y3) * phase
        y4 = stand_y4 + (down_y4 - stand_y4) * phase
        B = IK.ik(x1, x2, x3, x4, y1-60, y2-60, y3-60, y4-60)

    elif t < T1 + T2:
        phase = (t - T1) / T2
        # 从下犬式到上犬式
        x1 = down_x1 + (up_x1 - down_x1) * phase
        x2 = down_x2 + (up_x2 - down_x2) * phase
        x3 = down_x3 + (up_x3 - down_x3) * phase
        x4 = down_x4 + (up_x4 - down_x4) * phase
        y1 = down_y1 + (up_y1 - down_y1) * phase
        y2 = down_y2 + (up_y2 - down_y2) * phase
        y3 = down_y3 + (up_y3 - down_y3) * phase
        y4 = down_y4 + (up_y4 - down_y4) * phase
        B = IK.ik(x1, x2, x3, x4, y1-60, y2-60, y3-60, y4-60)

    elif t < T1 + T2 + T3:
        phase = (t - T1 - T2) / T3
        # 从上犬式回站立
        x1 = up_x1 + (stand_x1 - up_x1) * phase
        x2 = up_x2 + (stand_x2 - up_x2) * phase
        x3 = up_x3 + (stand_x3 - up_x3) * phase
        x4 = up_x4 + (stand_x4 - up_x4) * phase
        y1 = up_y1 + (stand_y1 - up_y1) * phase
        y2 = up_y2 + (stand_y2 - up_y2) * phase
        y3 = up_y3 + (stand_y3 - up_y3) * phase
        y4 = up_y4 + (stand_y4 - up_y4) * phase
        B = IK.ik(x1, x2, x3, x4, y1-60, y2-60, y3-60, y4-60)

    else:
        # 保持站立
        x1, x2, x3, x4 = 0, 0, 0, 0
        y1, y2, y3, y4 = 0, 0, 0, 0
        B = IK.ik(x1, x2, x3, x4, y1-60, y2-60, y3-60, y4-60)

    return B

# 拜年动作：后腿蹲地，两前腿抬起并上下摆动三下
def newyear(t, times=3):
    global x1, x2, x3, x4, y1, y2, y3, y4, B
    T1 = 0.3      # 从站立过渡到蹲地 + 前腿抬起准备
    T2 = 0.6      # 前腿上下摆动（拜三下）
    T3 = 0.3      # 恢复站立（可选，若希望保持拜年姿势可设为很大）

    if t < T1:
        phase = t / T1
        # 从站立姿态插值到拜年预备姿态
        # 左前腿 (x1,y1) 目标：前伸 20mm，抬高 50mm
        # 右前腿 (x2,y2) 目标：前伸 20mm，抬高 50mm
        # 左后腿 (x3,y3) 目标：前收 40mm，降低 -30mm
        # 右后腿 (x4,y4) 目标：前收 40mm，降低 -30mm
        target_x1, target_x2 = 20, 20
        target_x3, target_x4 = 40, 40
        target_y1, target_y2 = 50, 50
        target_y3, target_y4 = -30, -30

        x1 = target_x1 * phase
        x2 = target_x2 * phase
        x3 = target_x3 * phase
        x4 = target_x4 * phase
        # 使用与原 hands 相同的二次曲线插值 y 坐标
        curve = -1 * phase * phase + 2 * phase
        y1 = target_y1 * curve
        y2 = target_y2 * curve
        y3 = target_y3 * curve
        y4 = target_y4 * curve
        B = IK.ik(x1, x2, x3, x4,
                  y1-60, y2-60, y3-60, y4-60)

    elif t >= T1 and t < T1 + T2:
        phase = (t - T1) / T2
        # 在预备姿态基础上，前腿上下摆动（拜的动作）
        # 摆动幅度：y 方向 ±20mm，x 方向微调 ±10mm
        swing = sin(phase * times * 2 * pi)   # times=3 即三个完整正弦周期
        # 前腿抬起高度在 50 上下摆动
        y_offset = 20 * swing
        x_offset = 10 * swing   # 前腿随摆动轻微前后移动
        # 后腿保持蹲地不动
        x1 = 20 + x_offset
        x2 = 20 + x_offset
        x3 = 40
        x4 = 40
        y1 = 50 + y_offset
        y2 = 50 + y_offset
        y3 = -30
        y4 = -30
        B = IK.ik(x1, x2, x3, x4,
                  y1-60, y2-60, y3-60, y4-60)

    elif t >= T1 + T2 and t < T1 + T2 + T3:
        phase = (t - T1 - T2) / T3
        # 从拜年姿态恢复到站立（可选，若想保持拜年姿势可删掉此段）
        # 起始拜年姿态：前腿 (20,50)，后腿 (40,-30)
        # 目标站立姿态：全部 (0,0)
        curve = -1 * phase * phase + 2 * phase   # 二次曲线使恢复更自然
        x1 = 20 * (1 - curve)
        x2 = 20 * (1 - curve)
        x3 = 40 * (1 - curve)
        x4 = 40 * (1 - curve)
        y1 = 50 * (1 - curve)
        y2 = 50 * (1 - curve)
        y3 = -30 * (1 - curve)
        y4 = -30 * (1 - curve)
        B = IK.ik(x1, x2, x3, x4,
                  y1-60, y2-60, y3-60, y4-60)

    else:
        # 保持站立姿态
        x1 = x2 = x3 = x4 = 0
        y1 = y2 = y3 = y4 = 0
        B = IK.ik(x1, x2, x3, x4,
                  y1-60, y2-60, y3-60, y4-60)

    return B