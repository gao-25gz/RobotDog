# IK.py 运动学逆解
from math import asin, acos, atan, pi, sqrt, sin, cos, atan2, fabs


def ik(x1, x2, x3, x4, y1, y2, y3, y4):
    case = 0
    if case == 0:
        def solution_xz(X1, Z1, X2, Z2, dist1, dist2):
            # 计算两点之间的距离
            dx = X2 - X1
            dz = Z2 - Z1
            dist_p1p2 = sqrt(dx ** 2 + dz ** 2)
            # 检查无解情况
            if dist_p1p2 > dist1 + dist2 or dist_p1p2 < fabs(dist1 - dist2):
                return -1, -1, -1, -1
            # 计算单位向量
            if dist_p1p2 > 1e-10:  # 避免除以零
                u_x = dx / dist_p1p2
                u_z = dz / dist_p1p2
            else:
                # 如果两点重合，任意方向都可以
                u_x = 1.0
                u_z = 0.0
            # 计算投影长度
            a_val = (dist1 ** 2 - dist2 ** 2 + dist_p1p2 ** 2) / (2 * dist_p1p2)
            # 计算垂直距离的平方
            h_squared = dist1 ** 2 - a_val ** 2
            # 处理不同的情况
            if fabs(h_squared) < 1e-10:
                # 一个解（相切）
                x_sol = X1 + a_val * u_x
                z_sol = Z1 + a_val * u_z
                return x_sol, z_sol, 0, 0
            elif h_squared < 0:
                # 无实数解
                return []
            else:
                # 两个解（相交）
                h = sqrt(h_squared)
                # 中点
                m_x = X1 + a_val * u_x
                m_z = Z1 + a_val * u_z

                # 垂直向量（与u垂直）
                w_x = -u_z
                w_z = u_x

                # 两个交点
                sol1_x = m_x + h * w_x
                sol1_z = m_z + h * w_z
                sol2_x = m_x - h * w_x
                sol2_z = m_z - h * w_z
                return sol1_x, sol1_z, sol2_x, sol2_z

        # 旋转得到坐标
        def rotate_xz(x_center, y_center, x_target, y_target, angle, L):
            dx = x_target - x_center
            dy = y_target - y_center
            # 计算向量的长度（点4到点6的距离）
            distance = sqrt(dx ** 2 + dy ** 2)
            # 如果距离为0，则无法确定方向
            if distance == 0:
                return x_center, y_center
            # 计算当前向量与x轴正方向的夹角（逆时针为正）
            current_angle = atan2(dy, dx)
            # 顺时针旋转：新角度 = 当前角度 - 旋转角度
            new_angle = current_angle - angle
            # 计算旋转后的向量（长度为d=10）
            new_dx = L * cos(new_angle)
            new_dy = L * sin(new_angle)
            # 计算点的坐标
            x = x_center + new_dx
            y = y_center + new_dy

            return x, y

        def IK(X, Z):
            x0 = -12.7
            x5 = X
            y5 = Z

            d1_2 = (x0 - x5) * (x0 - x5) + (y5) * y5  # 左侧舵机与足端连线长度
            d2_2 = (x5) * x5 + (y5) * y5  # 右侧舵机与足端连线长度

            d3_2 = 1875  # o3与足端连线长度
            LA_2 = 625
            beta = acos((d2_2 + LA_2 - d3_2) / (2 * sqrt(LA_2) * sqrt(d2_2)))

            alpha = acos((x0 * x0 + d2_2 - d1_2) / (2 * x0 * sqrt(d2_2)))
            theta2 = beta - alpha
            x3Q, y3Q = 25 * cos(theta2), 25 * sin(theta2)

            x41, y41, x42, y42 = solution_xz(x5, y5, x3Q, y3Q, 25, 25)
            x4Q, y4Q = x41, y41
            x21, y21, x22, y22 = solution_xz(x4Q, y4Q, x0, 0, 25, 25)
            x2Q, y2Q = x21, y21
            theta1 = atan((y2Q) / (x2Q - x0))
            theta1 = theta1 * 180 / pi
            theta2 = 180 + theta2 * 180 / pi
            return theta1, theta2

        shank1, ham1 = IK(-x1, y1)

        shank2, ham2 = IK(-x2, y2)

        shank3, ham3 = IK(-x3, y3)

        shank4, ham4 = IK(-x4, y4)

        return ham1, ham2, ham3, ham4, shank1, shank2, shank3, shank4
    else:
        pass









