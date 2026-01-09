cmake_minimum_required(VERSION 2.8.3)
project(zdiai_msgs)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  jsk_recognition_msgs
  message_generation
  sensor_msgs
  std_msgs
)

add_message_files(
  DIRECTORY msg
  FILES
    AisDataFiltered.msg        
    AisDataList.msg   
    VisualData.msg     
    VisualDataList.msg 
    aismessageRecv.msg
    AisProjected.msg
    AisProjectedList.msg 

    ShipInfo.msg
    TrackInfo.msg
    PerceptionOutput.msg
    )

add_service_files(
  FILES RecognizeLightState.srv
)

generate_messages(
  DEPENDENCIES
    geometry_msgs
    jsk_recognition_msgs
    sensor_msgs
    std_msgs
)

catkin_package(
  CATKIN_DEPENDS
    geometry_msgs
    jsk_recognition_msgs
    message_runtime
    sensor_msgs
    std_msgs
)
