#!/usr/bin/env python3
import rospy
import tf2_ros
import geometry_msgs.msg
import tf_conversions

if __name__ == '__main__':
    rospy.init_node('static_camera_tf_broadcaster')

    br = tf2_ros.StaticTransformBroadcaster()
    static_tf = geometry_msgs.msg.TransformStamped()

    # 头信息
    static_tf.header.stamp = rospy.Time.now()
    static_tf.header.frame_id = "base_link_frd"     # 父坐标系
    static_tf.child_frame_id = "camera_link"    # 子坐标系

    # 平移 (相机在机体下方 0.32 m)
    static_tf.transform.translation.x = 0.0
    static_tf.transform.translation.y = 0.0
    static_tf.transform.translation.z = -0.32

    # 旋转 (绕 X 轴 -90°)
    q = tf_conversions.transformations.quaternion_from_euler(0, 1.5708, 0)  # RPY
    static_tf.transform.rotation.x = q[0]
    static_tf.transform.rotation.y = q[1]
    static_tf.transform.rotation.z = q[2]
    static_tf.transform.rotation.w = q[3]

    br.sendTransform(static_tf)
    rospy.spin()