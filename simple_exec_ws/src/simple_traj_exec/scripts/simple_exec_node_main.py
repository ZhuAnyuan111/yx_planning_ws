#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""simple_traj_exec 入口: 50Hz 主循环 + 10Hz 功能安全字后台线程。"""

import threading

import rospy

from simple_traj_exec.simple_exec_node import SimpleTrajExecNode


def main():
    rospy.init_node('simple_traj_exec_node')
    node = SimpleTrajExecNode()

    safety_thread = threading.Thread(target=node.publish_10hz_task, daemon=True)
    safety_thread.start()

    node.spin()


if __name__ == '__main__':
    main()