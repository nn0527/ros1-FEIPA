#!/usr/bin/env python3
# 命令行接管工具：向已运行的飞控管理节点申请把控制交给遥控器。
import sys
import rospy
from std_srvs.srv import Trigger


# 遥控接管入口：向接管服务发一次请求，打印结果并退出。
def main():
    rospy.init_node('request_rc_takeover', anonymous=True)
    try:
        rospy.wait_for_service('/attachment/rc_takeover', timeout=3.)
        reply = rospy.ServiceProxy('/attachment/rc_takeover', Trigger)()
        print(reply.message)
        return 0 if reply.success else 1
    except (rospy.ROSException, rospy.ServiceException) as error:
        print('接管请求失败：' + str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
