## System Architecture
This part of the git describes the online workflow. The software and hardware architecture enables real-time LiDAR processing, coordinate transformation, path planning, and AR visualization.

### 1. Software Architecture
The system consists of multiple devices running different software processes. To ensure
that these hardware components operate together correctly and provide meaningful
low-latency visualizations, a defined software workflow is required. The workflow consists
of four stages: Network Discovery & Connection, System Initialization, FastLIO-Unity
Alignment, and Continuous AR Visualization.
The first three stages can be considered initialization steps and only need to be executed
once after starting the system. They establish communication between the Raspberry
Pi and the Beam Pro, initialize the required subsystems, and align the FastLIO and
Unity coordinate systems. Afterwards, the system enters the continuous processing loop.

![Software Architecture](images_results/software_setup.png)

### 1.1. Software Workflow in More Detail
The following sequence diagram provides a more detailed overview of the system workflow and illustrates how the different threads communicate with each other.

![Software Workflow](images_results/software_workflow.png)

### 1.2. Software Workflow with Coordinate Systems
The following flow chart illustrates the system workflow with a focus on the different coordinate systems used throughout the processing pipeline. The XREAL One Pro glasses provide only 3DoF tracking, meaning that they track orientation but not position. To approximate a 6DoF pose, the glasses’ orientation is combined with the position estimated by FastLIO from the LiDAR. Because Unity and FastLIO use independently initialized coordinate systems, they must first be aligned. During initialization, the current glasses pose is recorded in both coordinate systems and used to compute a fixed transformation between them. This transformation is then applied to FastLIO positions before visualization in Unity, allowing LiDAR-based virtual objects to remain spatially aligned with the real environment.

![Software Workflow with Coordinate Systems](images_results/software_coord.png)

### 2. Hardware Architecture
The Livox Mid360 is connected to the Raspberry Pi 5 via Ethernet and provides the
sensor data stream. The Raspberry Pi 5 processes the
incoming LiDAR data and derives the terrain information required for the visualizations,
which is then transmitted to the Beam Pro.
Communication between the Raspberry Pi and the Beam Pro can be established either
wirelessly or through a wired connection. In wireless mode, the Raspberry Pi connects to
the Beam Pro’s hotspot. For a more stable, low-latency wired connection, the Raspberry
Pi is connected to the Beam Pro through a StarTech USB-C hub. Data is transmitted
using TCP and UDP.
The Beam Pro renders the visualizations. The XREAL One Pro glasses display them in
the skier’s field of view.

![Hardware Architecture](images_results/hardware_setup.png)

### 3. Notes on Hotspot Connection

The Raspberry Pi can be connected to the Beam Pro Wi-Fi network using the following steps. After the Netplan file has been created and applied once, the Wi-Fi settings are stored permanently. On the next boot, the Raspberry Pi will automatically reconnect to the same network. Therefore, the following steps only need to be performed during the initial setup. The netplan config can be found in the `beam_pro_wifi.yaml` file.

1. Boot the Raspberry Pi and wait until it has fully started.

2. Connect to the Raspberry Pi via SSH from another device:

   ```bash
   ssh -Y raspi-dev@XXX.XXX.XXX.XXX
   ```

3. Open or create the Netplan configuration:

   ```bash
   sudo nano /etc/netplan/beam_pro_wifi.yaml
   ```

4. If an old network profile exists, remove it first:

   ```bash
   nmcli connection show
   sudo nmcli connection delete <connection_name>
   ```

5. Set the correct permissions and apply the new Netplan configuration:

   ```bash
   sudo chmod 600 /etc/netplan/beam_pro_wifi.yaml
   sudo netplan generate
   sudo netplan apply
   ```

6. Check whether the Raspberry Pi is connected:

   ```bash
   nmcli device status
   ```

## 4. Run the System via Docker

The following steps describe how to build and run the processing pipeline on the Raspberry Pi using Docker.


```text
1. Pull the repository:

   cd ./outdoar_git_12322027/outdoar
   git pull


2. Connect the Raspberry Pi to the Beam Pro Hotspot.

   see chapter before


3. Check whether a Docker container is already running:

   docker ps

   If necessary, stop and remove the existing container:

   sudo docker stop fastlio_container
   sudo docker rm -f fastlio_container


4. Build the Docker image:
   
   cd ./outdoar_git_12322027/outdoar/ar-visualization-pipeline/2_Online_Visualization/raspi_processing
   sudo docker build -t fastlio .


5. Start the Docker container:

   sudo docker run -d \
   --privileged \
   --name fastlio_container \
   --restart unless-stopped \
   --network host \
   -e DISPLAY="$DISPLAY" \
   -v /tmp/.X11-unix:/tmp/.X11-unix \
   -v /var/run/dbus:/var/run/dbus \
   -v "$(realpath ../..):/workspace" \
   fastlio \
   bash -lc 'source /opt/ros/jazzy/setup.bash && cd /workspace/2_Online_Visualization/raspi_processing/Python_Project && exec python3 main.py'

   sudo docker logs -f fastlio_container

