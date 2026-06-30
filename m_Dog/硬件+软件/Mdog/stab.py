# stab.py
"""
姿态稳定补偿模块，基于IMU的俯仰角(pitch)和滚转角(roll)及陀螺仪数据，通过PID控制思想计算机身姿态调整量，输出四条腿的高度补偿值(y1~y4)用于步态稳定。
"""

Sta_Pitch = 0
Sta_Roll = 0
from math import tan,pi
def stab(roll,pitch,yaw,gyro_x_fitted,gyro_y_fitted,z):
  global Sta_Pitch,Sta_Roll
  pit_Kp_G=0.05
  pit_Kd_G=0.6
  rol_Kp_G=0.05
  rol_Kd_G=0.6
  pit_max_ang=25   #设定俯仰轴最大限制角度
  rol_max_ang=20   #设定滚转轴最大限制角度
  Sta_Pitch=Sta_Pitch-(pitch)*pit_Kp_G-gyro_x_fitted*pit_Kd_G
  '''
Kp决定系统对当前姿态偏差的反应强度。它直接对应姿态角误差（如当前俯仰角与目标0°的差值）。
增大Kp： 响应更快、更猛烈，能更快纠正姿态偏差 但过大导致振荡（机器狗来回晃动）
减小Kp： 响应更平缓、更稳定 但过小导致响应迟钝，无法及时纠正姿态
Kd基于姿态角速度（来自陀螺仪）进行调节。它预测未来趋势，提供阻尼作用，防止系统过冲和振荡。
增大Kd： 阻尼效果更强，能有效抑制振荡 但过大导致系统僵硬，响应迟缓
减小Kd： 系统更灵敏 但过小导致过冲和持续振荡
'''
  

  if Sta_Pitch>=pit_max_ang: 
    Sta_Pitch=pit_max_ang
  elif Sta_Pitch<=-pit_max_ang: 
    Sta_Pitch=-pit_max_ang

  Sta_Roll=Sta_Roll-(roll)*rol_Kp_G-gyro_y_fitted*rol_Kd_G

  if Sta_Roll>=rol_max_ang: 
    Sta_Roll=rol_max_ang
  elif Sta_Roll<=-rol_max_ang:
    Sta_Roll=-rol_max_ang     
  pitch_rad = Sta_Pitch*3.142 /180
  roll_rad = -Sta_Roll *3.142 /180

# 计算每条腿的高度调整量
  y1 = (45 * tan(pitch_rad)) + (35 * tan(roll_rad))  # 左前腿
  y2 = (45 * tan(pitch_rad)) + (-35 * tan(roll_rad)) # 右前腿
  y4 = (-45 * tan(pitch_rad)) + (35 * tan(roll_rad)) # 左后腿
  y3 = (-45 * tan(pitch_rad)) + (-35 * tan(roll_rad))# 右后腿
  if y1 <=-5:
      y1 = -5
  if y2 <= -5:
      y2 = -5
  if y3 <= -5:
      y3 = -5
  if y4 <= -5:
      y4 = -5
  if y1 >=15:
      y1 = 15
  if y2 >=15:
      y2=15
  if y3 >=15:
      y3=15      
  if y4 >=15:
      y4=15
  return 0,0,0,0,y1,y2,y3,y4
