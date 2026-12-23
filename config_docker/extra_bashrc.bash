alias test='ros2 run audio2_stream audio2_capture_node --ros-args -p device_name:=ros_mike'
alias play="ros2 topic pub -t 1 /play_file_remote audio2_stream_msgs/msg/PlayFile '{topic: \"/audio_stream_chunks\", path: \"demos/sounds/WAV_short.wav\"}'"
alias remote='ros2 run audio2_stream audio2_play_remote_node'
