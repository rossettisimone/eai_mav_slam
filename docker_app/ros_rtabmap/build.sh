# get path of this script, Dockerfile is in the same folder
docker_file_path=$( cd "$(dirname "${BASH_SOURCE[0]}")" ; pwd -P )

docker build -t ros_rtabmap -f $docker_file_path/Dockerfile $docker_file_path/../../
