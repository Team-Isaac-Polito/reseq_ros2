import argparse
import os
import shutil
import subprocess
import sys
import traceback

import yaml
from ament_index_python.packages import get_package_share_directory
from jinja2 import Environment, FileSystemLoader

# Set the path to the config directory relative to the scripts directory
description_pkg_dir = get_package_share_directory('reseq_description')
config_path = os.path.join(description_pkg_dir, 'config')
temp_path = os.path.join(config_path, 'temp')

# Ensure the temp directory exists
os.makedirs(temp_path, exist_ok=True)


# Function to clear the temp directory
def clear_temp_directory(version: str):
    if os.path.exists(os.path.join(temp_path, version)):
        shutil.rmtree(os.path.join(temp_path, version))
    os.makedirs(os.path.join(temp_path, version), exist_ok=True)


# Function to include and merge additional YAML files specified in the 'include' section
def create_configs(main_config, version: str, include_files):
    for key, file in include_files.items():
        file_path = os.path.join(config_path, version, file)
        with open(file_path, 'r') as f:
            included_config = yaml.safe_load(f)
            main_config.setdefault(key, {}).update(included_config[key])
    return main_config


# Function to copy the RealSense config file to the temp directory
def copy_realsense_config(realsense_config):
    src = os.path.join(config_path, realsense_config)
    dst = os.path.join(temp_path, realsense_config)
    if os.path.exists(src):
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        with open(src, 'r') as f_src, open(dst, 'w') as f_dst:
            f_dst.write(f_src.read())


# Function to copy the TOF config file to the temp directory
def copy_tof_config(tof_config):
    src = os.path.join(config_path, tof_config)
    dst = os.path.join(temp_path, tof_config)
    if os.path.exists(src):
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        with open(src, 'r') as f_src, open(dst, 'w') as f_dst:
            f_dst.write(f_src.read())


# Function to find the '/dev/video' device corresponding to each usb camera
def find_video_devices(num_cam):
    try:
        video_dev_output = subprocess.check_output(['v4l2-ctl', '--list-devices']).decode()
    except Exception as e:
        print(f'Error in finding USB cameras: {e}')
        return []
    if 'UC60 Video' not in video_dev_output:
        print('No camera device was found!')
        return []
    video_dev_output = video_dev_output.split('\n')
    dev_found = 0
    video_dev = []
    for i in range(0, len(video_dev_output)):
        if video_dev_output[i].startswith('UC60 Video'):
            video_dev.append(video_dev_output[i + 1].strip('\t'))
            dev_found += 1
        if dev_found == num_cam:
            break
    return video_dev


# Function to copy the i-th usb camera config file to the temp directory
def copy_usb_camera_config(usb_camera_config, devices, i):
    src = os.path.join(config_path, usb_camera_config)
    dst = os.path.join(temp_path, f'usb_camera_config_{i}')
    if os.path.exists(src):
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        with open(src, 'r') as f_src, open(dst, 'w') as f_dst:
            f_src_yaml = yaml.safe_load(f_src)
            f_src_yaml['/**']['ros__parameters']['video_device'] = devices[i]
            yaml.dump(f_src_yaml, f_dst)


# Function to generate final YAML configuration file
def generate_final_config(version: str, include_file):
    # Initialize main configuration with the include file content
    with open(os.path.join(config_path, version, include_file), 'r') as file:
        main_config = yaml.safe_load(file)

    # If include key is present, merge the included files
    if 'include' in main_config:
        include_files = main_config['include']
        main_config = create_configs(main_config, version, include_files)

        # Copy the RealSense config file to the temp directory
        if 'realsense_config' in main_config:
            copy_realsense_config(main_config['realsense_config'])

        # Copy the TOF config file to the temp directory
        if 'tof_config' in main_config:
            copy_tof_config(main_config['tof_config'])

        # Genearate a config file for each usb camera, then copy all of them in the temp directory
        if 'usb_camera_config' in main_config:
            cameras = True
            for sensor in main_config['sensors']:
                name = list(sensor.keys())[0]
                if name == 'usb_cameras':
                    if sensor[name]:
                        num_usb_cam = sensor[name]
                        devices = find_video_devices(num_usb_cam)
                        if len(devices) < num_usb_cam:
                            print(f'{num_usb_cam - len(devices)} cameras were not found!')
                        if devices:
                            for i in range(0, len(devices)):
                                copy_usb_camera_config(
                                    main_config['usb_camera_config'], devices, i
                                )
                        else:
                            cameras = False

            # If cameras are not present, then set usb cameras to False in the final config file
            if not cameras:
                for sensor in main_config['sensors']:
                    name = list(sensor.keys())[0]
                    if name == 'usb_cameras':
                        sensor[name] = False

        # Save the final merged configuration to a temporary YAML file
        temp_filename = f'{os.path.splitext(include_file)[0]}.yaml'
        with open(os.path.join(temp_path, version, temp_filename), 'w') as outfile:
            yaml.dump(main_config, outfile, default_flow_style=False)


# Function to generate reseq_controllers.yaml based on the number of modules and parameters
# from the generic file using Jinja2 templates
def generate_controllers_config(
    version: str,
    generic_config_file,
    use_sim_time: bool,
    no_body_controllers: bool,
    no_arm_controllers: bool,
    sim_tracks: bool = False,
):
    # Prepare template context
    context = {
        'use_sim_time': use_sim_time,
        'sim_tracks': sim_tracks,
        'body_controllers': not no_body_controllers,
        'yaw_controllers': not no_body_controllers,
        'pitch_controllers': not no_body_controllers,
        'arm_controller': not no_arm_controllers and version == 'mk2',
        'num_modules': 0,
        'wheel_separation': 0.0,
        'wheel_radius': 0.0,
    }

    # Load configuration data if body controllers are needed
    if not no_body_controllers:
        with open(os.path.join(temp_path, version, generic_config_file), 'r') as file:
            generic_config = yaml.safe_load(file)

        ftl_controller_file = generic_config['include']['ftl_controller_consts']
        with open(os.path.join(config_path, version, ftl_controller_file), 'r') as file:
            ftl_controller_config = yaml.safe_load(file)

        context['num_modules'] = generic_config['num_modules']
        context['wheel_separation'] = ftl_controller_config['ftl_controller_consts']['d']
        context['wheel_radius'] = ftl_controller_config['ftl_controller_consts']['r_eq']

    # Setup Jinja2 environment
    template_dir = os.path.join(config_path, 'templates')
    jinja_env = Environment(
        loader=FileSystemLoader(template_dir), trim_blocks=True, lstrip_blocks=True
    )

    # Render template
    template = jinja_env.get_template('reseq_controllers.yaml.j2')
    output = template.render(context)

    # Write output file
    with open(os.path.join(temp_path, 'reseq_controllers.yaml'), 'w') as outfile:
        outfile.write(output)


if __name__ == '__main__':
    # Using argparse to tidily manage args from command line
    parser = argparse.ArgumentParser(
        usage='Usage: python generate_configs.py <config_file>',
        description='Use this python file to generate configurations in the /config/temp folder.',
    )
    parser.add_argument(
        'config_file',
        help='Configuration file name/realative path',
    )
    parser.add_argument(
        '--use_sim_time',
        '-s',
        action='store_true',
        required=False,
        default=False,
        help='Set this to true if you want all nodes described\n            in the configuration files to use the Simulation Time',
    )
    parser.add_argument(
        '--version',
        '-v',
        help='Version of the robot [mk1-mk2]',
        default='mk1',
        required=True,
        choices=['mk1', 'mk2'],
    )
    parser.add_argument(
        '--no_body_controllers',
        action='store_true',
        help='Flag for omitting the controllers of the body (diff drive controllers)',
    )
    parser.add_argument(
        '--no_arm_controllers',
        action='store_true',
        help='Flag for omitting the controllers of the arm',
    )
    parser.add_argument(
        '--sim_tracks',
        action='store_true',
        help='Gazebo with tracks: only the rear wheels are driven, like on the real robot',
    )

    args = parser.parse_args()
    config_file = args.config_file
    use_sim_time = args.use_sim_time
    version = args.version  # 'mk1' or 'mk2'
    no_body_controllers = args.no_body_controllers
    no_arm_controllers = args.no_arm_controllers

    try:
        # Clear the temp directory before generating new configs
        clear_temp_directory(version)
        generate_final_config(version, config_file)
        # Generate reseq_controllers.yaml to avoid fatal errors
        generate_controllers_config(
            version,
            config_file,
            use_sim_time,
            no_body_controllers,
            no_arm_controllers,
            args.sim_tracks,
        )
        sys.exit(0)
    except Exception as e:
        print(f'Error generating configuration files: {e}')
        traceback.print_exception(e)
        sys.exit(1)
