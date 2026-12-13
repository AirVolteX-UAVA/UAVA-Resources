import serial
from time import sleep
import rospy
from std_msgs.msg import String


if __name__ == '__main__':
    radiation_sensor_serial = serial.Serial('/dev/ttyUSB0', timeout=0.5)
    radiation_sensor_serial.baudrate = 9600
    radiation_sensor_serial.stopbits = serial.STOPBITS_ONE
    radiation_sensor_serial.bytesize = serial.EIGHTBITS
    radiation_sensor_serial.parity = serial.PARITY_NONE
    
    if radiation_sensor_serial.isOpen() :
        print("Successfully opened Radiation sensor serial")
    else :
        print("Radiation sensor serial opening failed")

    COMMAND_TO_GET_RADIATION_VALUES = b'\x01\x03\x00\x01\x00\x02\x95\xCB'

    radiation_value_pub = rospy.Publisher('radiation_value', String, queue_size=10)
    rospy.init_node('talker', anonymous=True)
    rate = rospy.Rate(10) # 10hz

    while True:
        radiation_sensor_serial.write(COMMAND_TO_GET_RADIATION_VALUES)
        radiation_value_bytes = radiation_sensor_serial.read_all()
        if radiation_value_bytes != b'' :
            if radiation_value_bytes == b'\x01\x03\x04\xF6\xFF\xFF\xFF\xF8\x3B':
                print("Sensor preheating, please try again later !!")
                exit()
            # print("receive: " + str(radiation_value_bytes))
            radiation_value_num1 = int(radiation_value_bytes.hex()[6:8],16)
            radiation_value_num2 = int(radiation_value_bytes.hex()[8:10],16)
            radiation_value_num3 = int(radiation_value_bytes.hex()[10:12],16)
            radiation_value_num4 = int(radiation_value_bytes.hex()[12:14],16)
            radiation_value = radiation_value_num1 + radiation_value_num2 * (0x100)\
                + radiation_value_num3 * (0x10000) + radiation_value_num4 * (0x1000000)
            # print(radiation_value)
            # create_radiation_record_file = open('/home/heh/chongqing/radiation_value.txt','w')
            # create_radiation_record_file.write(str(radiation_value))
            # create_radiation_record_file.close()

            # rospy.loginfo(str(radiation_value))
            radiation_value_pub.publish(str(radiation_value))
            rate.sleep()
        sleep(0.5)