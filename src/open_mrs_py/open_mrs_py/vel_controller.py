import math
import numpy as m
from enum import Enum

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32
from std_msgs.msg import Int32MultiArray
from std_msgs.msg import Float32MultiArray, MultiArrayDimension
from open_mrs_srv_msg.srv import SetSelfAlert
from open_mrs_srv_msg.msg import DESOMsg
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

class Modes(Enum):
    WORKING = 0
    TRANSIENT = 1
    LEFT = 2
    LEAVING = 3

class VelController(Node): 

    self_idx = 0
    num_robot = 0
    self_frame = "mec_car"
    timer_period = 1.0/100.0
    tk = 0

    # 2 lowest bits are used to indicate the leaving state of the robot, 6 high bits 
    # indicate robot indices
    self_leave_alert = 0x0000 
    
    other_frame = []
    rho = []
    rel_x = []
    rel_y = []
    rel_th = []
    connection = [] # indicates whether two robots are connected (1) or disconnected (0)
    work_mode = [] # 4 states: 0 working, 1 transient, 2 left, 3 leaving
    theta = 0.0
    mode = 0x0000 # 4 states: 0 working, 1 transient, 2 left, 3 leaving
    # l_flag = -1 # indicates which robot is trying to leave
    v_max = 5.0
    w_max = 5.0
    xzd = None

    v_0 = 0.5
    theta_f = 0.0
    k_th = 2.0
    k_v = 5.0
    k_rho = 0.2
    max_d = 2.0
    min_d = 0.05
    epsilon = 0.1
    epsilon_R = 0.5
    epsilon_d = 0.3
    ke1 = 3.0
    ke2 = 20.0
    # min_d = 0.4

    x_h = []
    y_h = []
    vx_h = []
    vy_h = []
    x_hi = None 
    y_hi = None

    def __init__(self):
        super().__init__('vel_controller')

        self.declare_parameter('self_idx', 1)
        self.declare_parameter('num_robot', 2)

        self.self_idx = self.get_parameter('self_idx').get_parameter_value().integer_value
        self.num_robot = self.get_parameter('num_robot').get_parameter_value().integer_value
        self.self_frame = f"mec_car{self.self_idx}"
        self.self_leave_alert = (self.self_idx << 2)

        for i in range(self.num_robot): 
            self.other_frame.append(f'mec_car{i}')
            self.get_logger().info(f'Append mec_car{i}')

        self.rho = [0.0]*(self.num_robot)
        self.rel_x = [0.0]*(self.num_robot)
        self.rel_y = [0.0]*(self.num_robot)
        self.rel_th = [0.0]*(self.num_robot)
        self.work_mode = [0]*(self.num_robot)
        self.connection = [0]*(self.num_robot)
        self.xzd = [[0.0 for _ in range(2)] for _ in range(self.num_robot)]
        self.init_xzd()

        self.x_h = [0.0]*(self.num_robot)
        self.y_h = [0.0]*(self.num_robot)
        self.vx_h = [0.0]*(self.num_robot)
        self.vy_h = [0.0]*(self.num_robot)
        self.x_hi = [[0.0 for _ in range(self.num_robot)] for _ in range(self.num_robot)]
        self.y_hi = [[0.0 for _ in range(self.num_robot)] for _ in range(self.num_robot)]

        self.tf_buffer_ = Buffer()
        self.tf_listener_ = TransformListener(self.tf_buffer_, self)
        self.cmd_vel_pub_ = self.create_publisher(Twist, f'/mec_car{self.self_idx}/cmd_vel', 10)
        self.alert_pub_ = self.create_publisher(Int32, '/alert', 10) # Alert this robot is leaving
        self.mode_pub_ = self.create_publisher(Int32, f'/mec_car{self.self_idx}/mode', 10) # publish controller mode to Unity
        # self.connection_pub_ = self.create_publisher(Int32MultiArray, f'/mec_car{self.self_idx}/connected', 10) # publish connectivity info to Unity
        self.alert_sub_ = self.create_subscription(Int32, '/alert', self.alert_cb, 10)
        self.self_alert_srv_ = self.create_service(SetSelfAlert, 
                                                f'/mec_car{self.self_idx}/self_alert_srv', 
                                                self.self_alert_cb)
        self.eso_pub_ = self.create_publisher(DESOMsg, f'/mec_car{self.self_idx}/eso', 10)
        self.eso_sub_ = self.create_subscription(DESOMsg, f'/eso', self.eso_cb, 10)

        self.timer = self.create_timer(self.timer_period, self.vel_control)

    def eso_cb(self, msg):
        for i in range(self.num_robot):
            self.x_hi[i][0:self.num_robot] = msg.data[i*2*self.num_robot : i*2*self.num_robot+self.num_robot]
            self.y_hi[i][0:self.num_robot] = msg.data[i*2*self.num_robot+self.num_robot : (i+1)*2*self.num_robot]


    def self_alert_cb(self, request, response): 
        full_msg = 0xfffffffc + request.mode # prepare input data
        self.self_leave_alert = (self.self_idx << 2) + 0x0003 # reset state of this robot
        self.self_leave_alert &= full_msg

        self.mode = request.mode

        pub_msg = Int32()
        pub_msg.data = self.self_leave_alert
        self.alert_pub_.publish(pub_msg)
        self.mode_pub_.publish(Int32(data=self.mode))

        return response
    
    
    def alert_cb(self, msg):
        mode_msg = Int32()
        if (msg.data>>2)==self.self_idx:
            return

        # Update the work mode of the robot that sent the alert message, and update the mode of this robot if connected to the leaving robot        
        for idx, state in enumerate(self.work_mode):
            if (msg.data>>2) == idx:
                self.work_mode[idx] = msg.data & 0x0003
                if (msg.data & 0x0003) == Modes.LEAVING.value and self.connection[idx]:
                    self.mode |= Modes.TRANSIENT.value
                    # self.l_flag = idx
                    mode_msg.data = self.mode
                    self.mode_pub_.publish(mode_msg)
                # elif (msg.data & 0x0003) == Modes.LEFT.value and self.connection[idx]: 
                #     self.mode = Modes.WORKING.value
                #     # self.l_flag = -1
                #     mode_msg.data = self.mode
                #     self.mode_pub_.publish(mode_msg)
                break
        
        # self.get_logger().info(f'Turtlebot{self.self_idx}: {self.mode}')


    def pub_eso(self):
        msg = DESOMsg()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.self_frame

        rows = MultiArrayDimension()
        rows.label = "rows"
        rows.size = 1
        rows.stride = 2 * self.num_robot
        cols = MultiArrayDimension()
        cols.label = "cols"
        cols.size = 2 * self.num_robot
        cols.stride = 2 * self.num_robot

        msg.layout.dim = [rows, cols]
        msg.data = self.x_h + self.y_h
        self.eso_pub_.publish(msg)


    def vel_control(self):
        msg = Twist()

        if self.mode == Modes.LEFT.value:
            self.cmd_vel_pub_.publish(msg)
            self.connection = [0]*(self.num_robot)
            return 
        
        self.get_relative_pos()
        self.dObserver()

        if self.mode == Modes.LEAVING.value:
            if self.is_connected(): 
                self.mode = Modes.LEFT.value
                self.self_leave_alert = Modes.LEFT.value + (self.self_idx<<2)
                alert_msg = Int32()
                alert_msg.data = self.self_leave_alert
                self.alert_pub_.publish(alert_msg)
                self.mode_pub_.publish(Int32(data=self.mode))

            self.pub_eso()
            self.cmd_vel_pub_.publish(msg)
            return 

        # delta = self.pJpz()
        
        if self.mode == Modes.WORKING.value: 
            delta = self.pFpz()
            msg.linear.x = -self.k_v*(delta[0]*m.cos(self.theta) + delta[1]*m.sin(self.theta))
            msg.linear.y = -self.k_v*(delta[1]*m.cos(self.theta) - delta[0]*m.sin(self.theta))

        elif self.mode == Modes.TRANSIENT.value: 
            delta = self.pTpz()
            msg.linear.x = -self.k_v*(delta[0]*m.cos(self.theta) + delta[1]*m.sin(self.theta))
            msg.linear.y = -self.k_v*(delta[1]*m.cos(self.theta) - delta[0]*m.sin(self.theta))

        # if m.abs(msg.linear.x) > m.abs(self.v_max): 
        #     msg.linear.x = self.v_max*m.sign(msg.linear.x)
        # if m.abs(msg.linear.y) > m.abs(self.v_max): 
        #     msg.linear.y = self.v_max*m.sign(msg.linear.y)

        ## Delayed start to let DESO converge first
        # if self.tk < 300:
        #     self.tk = self.tk+1
        #     return

        self.cmd_vel_pub_.publish(msg)
        self.pub_eso()


    # Consensus cost gradient 
    def pJpz(self): 
        delta = [0.0, 0.0]

        # if self.mode == Modes.TRANSIENT.value:
        #     for i in range(self.num_robot):
        #         if self.connection[i] and self.work_mode[i] == Modes.LEAVING.value:
        #             delta[0] += (2*self.rel_x[i]/((self.max_d-self.rho[i])**2) + 
        #                 2*self.rel_x[i]*self.rho[i]/(self.max_d-self.rho[i])**3)
        #             delta[1] += (2*self.rel_y[i]/((self.max_d-self.rho[i])**2) + 
        #                 2*self.rel_y[i]*self.rho[i]/(self.max_d-self.rho[i])**3)

        #     return delta

        for i in range(self.num_robot): 
            if self.connection[i] == 0 or self.self_idx == i:
                continue
            
            delta[0] += (2*self.rel_x[i]/((self.max_d-self.rho[i])**2) + 
                2*self.rel_x[i]*self.rho[i]/(self.max_d-self.rho[i])**3)
            delta[1] += (2*self.rel_y[i]/((self.max_d-self.rho[i])**2) + 
                2*self.rel_y[i]*self.rho[i]/(self.max_d-self.rho[i])**3)
            
        return delta 


    # Formation cost gradient
    def pFpz(self):
        delta = [0.0, 0.0]
        if self.mode != Modes.WORKING.value:
            self.get_logger().error(f"mec_car{self.self_idx}: not in working mode, mode={self.mode}")
            return delta

        for i in range(self.num_robot): 
            # if self.connection[i] == 0 or self.self_idx == i:
            #     continue
            if self.self_idx == i:
                continue

            zd = [0.0, 0.0]
            # pJ1 = self.pJ_ca(i)
            pJ1 = [0.0, 0.0]
            zd[0] = self.xzd[i][0] - self.xzd[self.self_idx][0]
            zd[1] = self.xzd[i][1] - self.xzd[self.self_idx][1]

            if self.connection[i] == 0:
                delta[0] += (self.x_h[i] + zd[0])
                delta[1] += (self.y_h[i] + zd[1])
                # continue
            else:
                delta[0] += 0.3*(self.rel_x[i] + zd[0]) + 0.5*pJ1[0]
                delta[1] += 0.3*(self.rel_y[i] + zd[1]) + 0.5*pJ1[1]
                keep_edge = True
                neibrs = [
                    idx for idx in range(self.num_robot)
                    if idx != self.self_idx and self.connection[idx]
                ]
                for neibr_i in neibrs:
                    if neibr_i == i:
                        continue
                    dx = self.rel_x[neibr_i] - self.rel_x[i]
                    dy = self.rel_y[neibr_i] - self.rel_y[i]
                    if dx**2 + dy**2 <= (self.max_d-self.epsilon)**2:
                        keep_edge = False
                        break

                if keep_edge:
                # if not self.is_connected():
                    # if self.self_idx == 1:
                    #     self.get_logger().info(f"mec_car{self.self_idx}: keep connection with {i}")
                    pJ2 = self.pJ_cp(i)
                    delta[0] += pJ2[0]
                    delta[1] += pJ2[1]

        return delta


    # Transient cost gradient to form connected subgraph
    def pTpz(self): 
        delta = [0.0, 0.0]
        if self.mode != Modes.TRANSIENT.value:
            self.get_logger().error(f"mec_car{self.self_idx}: not in transient mode, mode={self.mode}")
            return delta

        for i in range(self.num_robot):
            if self.connection[i] == 0 or self.self_idx == i:
                continue

            if self.work_mode[i] == Modes.LEAVING.value:
                neibrs_i = self.get_neighbors_eso(i)
                if len(neibrs_i) == 0:
                    continue
                else:
                    for ii in neibrs_i:
                        delta[0] += self.x_h[i]
                        delta[1] += self.y_h[i]       
        
        return delta


    def get_neighbors_eso(self, idx):
        neibrs = []
        for i in range(self.num_robot):
            if i == self.self_idx or i == idx:
                continue
            dx = self.x_h[i] - self.x_h[idx]
            dy = self.y_h[i] - self.y_h[idx]
            if dx**2 + dy**2 <= (self.max_d-self.epsilon)**2:
                neibrs.append(i)
        return neibrs


    def dObserver(self):
        for i in range(self.num_robot):
            if self.self_idx == i:
                continue
            xd, yd, vxd, vyd = self.obsvr4Leader(i)
            self.x_h[i] += self.timer_period*(self.vx_h[i] + xd)
            self.y_h[i] += self.timer_period*(self.vy_h[i] + yd)
            self.vx_h[i] += self.timer_period*(vxd)
            self.vy_h[i] += self.timer_period*(vyd)


    def obsvr4Leader(self, leader_idx):
        xd = 0.0
        yd = 0.0
        vxd = 0.0
        vyd = 0.0

        for i in range(self.num_robot):
            if self.connection[i] == 0 or self.self_idx == i:
                continue
            else: 
                if i == leader_idx:
                    xd -= self.ke1*(self.x_h[i] - self.rel_x[i])
                    yd -= self.ke1*(self.y_h[i] - self.rel_y[i])
                    vxd -= self.ke2*(self.x_h[i] - self.rel_x[i])
                    vyd -= self.ke2*(self.y_h[i] - self.rel_y[i])
                else:
                    xd -= self.ke1*(self.x_h[leader_idx]-self.x_hi[i][leader_idx] - self.rel_x[i])
                    yd -= self.ke1*(self.y_h[leader_idx]-self.y_hi[i][leader_idx] - self.rel_y[i])
                    vxd -= self.ke2*(self.x_h[leader_idx]-self.x_hi[i][leader_idx] - self.rel_x[i])
                    vyd -= self.ke2*(self.y_h[leader_idx]-self.y_hi[i][leader_idx] - self.rel_y[i])

        return xd, yd, vxd, vyd

                
    def is_connected(self): 
        """Check whether the robots connected to self form a connected subgraph."""
        neighbors = [
            idx for idx in range(self.num_robot)
            if idx != self.self_idx and self.connection[idx]
        ]
        if len(neighbors) <= 1:
            return True

        adjacency = m.zeros((len(neighbors), len(neighbors)))
        for i, robot_i in enumerate(neighbors):
            for j in range(i + 1, len(neighbors)):
                robot_j = neighbors[j]
                dx = self.rel_x[robot_i] - self.rel_x[robot_j]
                dy = self.rel_y[robot_i] - self.rel_y[robot_j]
                if dx**2 + dy**2 <= (self.max_d-self.epsilon)**2:
                    adjacency[i, j] = 1.0
                    adjacency[j, i] = 1.0

        laplacian = m.diag(adjacency.sum(axis=1)) - adjacency
        algebraic_connectivity = m.linalg.eigvalsh(laplacian)[1]
        return bool(algebraic_connectivity > 1e-9)
    

    def get_relative_pos(self):
        try: 
            tf_ = self.tf_buffer_.lookup_transform('odom', self.self_frame, rclpy.time.Time())
        except TransformException as ex:
            self.get_logger().warning('Unable to find self pose. ')
            return

        qx = tf_.transform.rotation.x
        qy = tf_.transform.rotation.y
        qz = tf_.transform.rotation.z
        qw = tf_.transform.rotation.w
        self.theta = self.yaw_from_quat(qx, qy, qz, qw)

        hasLeavingNeibr = False
        for idx, frame in enumerate(self.other_frame):
            if idx == self.self_idx:
                continue

            try:
                tf_ = self.tf_buffer_.lookup_transform(self.self_frame, frame, rclpy.time.Time())
            except TransformException as ex:
                self.get_logger().warning('Unable to find frames. ')
                continue

            qx = tf_.transform.rotation.x
            qy = tf_.transform.rotation.y
            qz = tf_.transform.rotation.z
            qw = tf_.transform.rotation.w

            self.rel_x[idx] = -tf_.transform.translation.x # robot_i.rel_x[robot_j] = x[i] - x[j] in i's frame, following terms the same
            self.rel_y[idx] = -tf_.transform.translation.y
            self.rel_x[idx], self.rel_y[idx] = self.to_odom_frame(self.rel_x[idx], self.rel_y[idx], self.theta)
            self.rel_th[idx] = -self.yaw_from_quat(qx, qy, qz, qw)

            self.rho[idx] = math.sqrt(self.rel_x[idx]**2+self.rel_y[idx]**2) 

            if (self.rho[idx] > self.max_d) or self.work_mode[idx] == Modes.LEFT.value:
                self.connection[idx] = 0
            elif self.rho[idx] <= self.max_d-self.epsilon and (self.work_mode[idx] == Modes.WORKING.value or self.work_mode[idx] == Modes.TRANSIENT.value):
                self.connection[idx] = 1

            if self.connection[idx] == 1 and self.work_mode[idx] == Modes.LEAVING.value:
                hasLeavingNeibr = True
                if self.mode == Modes.WORKING.value:
                    self.mode = Modes.TRANSIENT.value
                    # self.l_flag = idx
                    mode_msg = Int32()
                    mode_msg.data = self.mode
                    self.mode_pub_.publish(mode_msg)

        if not hasLeavingNeibr and self.mode == Modes.TRANSIENT.value:
            self.mode = Modes.WORKING.value
            mode_msg = Int32()
            mode_msg.data = self.mode
            self.mode_pub_.publish(mode_msg)


    def yaw_from_quat(self, x, y, z, w):
        t1 = 2.0*(w*z + x*y)
        t2 = 1.0 - 2.0*(y**2 + z**2)
        yaw = m.arctan2(t1,t2)
        return yaw
    

    def to_odom_frame(self, dx, dy, theta):
        dx_o = dx*m.cos(theta) - dy*m.sin(theta)
        dy_o = dx*m.sin(theta) + dy*m.cos(theta)
        
        return dx_o, dy_o


    def init_xzd(self):
        ## Square shape formation
        # self.xzd[0][0] = -0.5
        # self.xzd[0][1] = -0.5
        # self.xzd[1][0] = -0.5
        # self.xzd[1][1] = 0.5
        # self.xzd[2][0] = 0.5
        # self.xzd[2][1] = 0.5
        # self.xzd[3][0] = 0.5
        # self.xzd[3][1] = -0.5
        # self.xzd[4][0] = 0.0
        # self.xzd[4][1] = 0.0

        ## Line shape formation
        for i in range(self.num_robot):
            self.xzd[i][0] = i*1.2
            self.xzd[i][1] = 0.0


    # Connectivity preservation gradient
    def pJ_cp(self, idx):
        delta = [0.0, 0.0]
        if self.rho[idx] < self.max_d - self.epsilon_R or self.rho[idx] < 1e-9:
            return delta

        delta[0] = 2.0*self.rel_x[idx]*(self.rho[idx]-self.max_d+self.epsilon_R)/pow(self.max_d - self.rho[idx], 2) + \
            2.0*self.rel_x[idx]*pow(self.rho[idx]-self.max_d+self.epsilon_R, 2)/pow(self.max_d - self.rho[idx], 3)/self.rho[idx]
        delta[1] = 2.0*self.rel_y[idx]*(self.rho[idx]-self.max_d+self.epsilon_R)/pow(self.max_d - self.rho[idx], 2) + \
            2.0*self.rel_y[idx]*pow(self.rho[idx]-self.max_d+self.epsilon_R, 2)/pow(self.max_d - self.rho[idx], 3)/self.rho[idx]

        return delta


    # Collision avoidance gradient
    def pJ_ca(self, idx):
        delta = [0.0, 0.0]
        if self.rho[idx] > self.min_d + self.epsilon_d or self.rho[idx] < 1e-9:
            return delta

        delta[0] = -2.0*self.rel_x[idx]*(self.min_d-self.rho[idx]+self.epsilon_d)/pow(self.rho[idx]-self.min_d, 2)/self.rho[idx] - \
            2.0*self.rel_x[idx]*pow(self.min_d-self.rho[idx]+self.epsilon_d, 2)/pow(self.rho[idx]-self.min_d, 3)/self.rho[idx]
        delta[1] = -2.0*self.rel_y[idx]*(self.min_d-self.rho[idx]+self.epsilon_d)/pow(self.rho[idx]-self.min_d, 2)/self.rho[idx] - \
            2.0*self.rel_y[idx]*pow(self.min_d-self.rho[idx]+self.epsilon_d, 2)/pow(self.rho[idx]-self.min_d, 3)/self.rho[idx]

        ## Collision avoidance force is 0.6 rad away from the direction of the normal collision avoidance force
        # delta[0] = (delta[0]*m.cos(0.6) + delta[1]*m.sin(0.6))
        # delta[1] = (delta[1]*m.cos(0.6) - delta[0]*m.sin(0.6))

        return delta

    

def main(args=None):
    rclpy.init(args=args)
    vel_controller = VelController()

    try:
        rclpy.spin(vel_controller)
    except KeyboardInterrupt:
        pass
    
    vel_controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
    