using System;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

using Debug = UnityEngine.Debug;


public class OdometryTracking : MonoBehaviour
{
    // --------------------------------------------------
    // UDP
    // --------------------------------------------------

    [Header("UDP-Receiver Odometry")]
    [SerializeField]
    private int odometryUdpPort;
    private UdpClient odometryUdpClient;
    private Thread odometryUdpThread;
    private volatile bool odometryUdpRunning = false;
    private readonly object odometryLock = new object();

    // !!Position and Orientation are in GRAVITY ALIGNED FAST LIO WORLD COORDINATE SYSTEM!!
    private OdometryDTO latestOdometry;
    private bool hasNewOdometry;


    // --------------------------------------------------
    // REFERENCES
    // --------------------------------------------------

    [Header("Coordinate Frames")]
    [SerializeField]
    private Transform worldAnchor;
    [SerializeField]
    private Transform unityCamera;


    // --------------------------------------------------
    // SESSION STATE
    // --------------------------------------------------

    // (waitingForFirstSessionPose,alignmentInitialized)
    // (false, false) -> 1.nothing happens
    // (true,  false) -> 2.first pose alignment
    // (false, true ) -> 3.normal tracking
    private bool waitingForFirstSessionPose;
    private bool alignmentInitialized;

    private string activeFastLioSessionId = string.Empty;


    // --------------------------------------------------
    // CALIBRATION STATE
    // --------------------------------------------------

    // Fixed hardware extrinsics.
    // Position of the glasses origin relative to the LiDAR origin,
    // expressed in the LiDAR coordinate system.
    [Header("Lidar to Glasses Rigid Transformation")]
    [SerializeField]
    private Vector3 glassesPositionInLidar = new Vector3(0.10f, 0.0f, -0.20f);  // Vector3.zero; //new Vector3(0.10f, 0.0f, -0.12f);  

    // Rotation of the glasses relative to the LiDAR.
    [SerializeField]
    private Quaternion glassesRotationInLidar = Quaternion.identity; //Quaternion.AngleAxis(10f, new Vector3(0f, 1f, 0f));

    // camera pose and orientation when starting calibration (when sending START_REQUEST)
    private Vector3 unityCameraPositionAtStart;
    private Quaternion unityCameraRotationAtStart; // only yaw 


    private Vector3 anchorPositionAtStart;
    private Quaternion anchorRotationAtStart;


    // ros pose and orientation when starting calibration (when sending START_REQUEST)
    private Vector3 initialRosPosition; // in GRAVITY ALIGNED FAST LIO WORLD COORDINATE SYSTEM 


    private Quaternion rosToUnityAlignment;


    // --------------------------------------------------
    // UNITY METHODS
    // --------------------------------------------------

    /**
        Initializes the ROS communication used for system commands
        and starts the UDP odometry receiver.
    */
    private void Start()
    {
        // start udp receiver of odometry
        StartOdometryUdpReceiver();
    }


    private static Vector3 RotateRosVectorByYaw(Quaternion rosOrientation, Vector3 vector)
    {
        // ROS quaternion: x, y, z, w
        float x = rosOrientation.x;
        float y = rosOrientation.y;
        float z = rosOrientation.z;
        float w = rosOrientation.w;

        // ROS yaw around +Z
        float yaw = Mathf.Atan2(
            2.0f * (w * z + x * y),
            1.0f - 2.0f * (y * y + z * z)
        );

        float c = Mathf.Cos(yaw);
        float s = Mathf.Sin(yaw);

        return new Vector3(
            c * vector.x - s * vector.y,
            s * vector.x + c * vector.y,
            vector.z
        );
    }


    /**
        Processes the newest odometry DTO on the Unity main thread.
        The first pose initializes the ROS-to-Unity alignment and
        subsequent poses update the world anchor position.

        1. FastLIO LiDAR Pose → 
        2. Extrinsic Transformation → 
        3. AR Glasses Pose in ROS →
        4. ROS-to-Unity Coordinate Mapping → 
        5. World Alignment

        1. World ROS -> 
        2. Gravity World ROS -> 
        3. Lidar Coord ROS -> 
        4. Glasses Coord ROS -> 
        5. Glasses Coord Unity

     */
    private void LateUpdate()
    {

        
        if (!waitingForFirstSessionPose && !alignmentInitialized)
        {
            return;
        }

        // get latest odometry
        OdometryDTO currentOdometry;

        lock (odometryLock)
        {

            if (!hasNewOdometry)
            {
                return;
            }

            currentOdometry = latestOdometry;

            latestOdometry = null;
            hasNewOdometry = false;
        }


        /** 
            Transformation of POSE and ORIENTATION of /OdometryGravity:
            correction of gravity already applied

            GRAVITY ALIGNED FAST LIO WORLD COORDINATE SYSTEM -> GRAVITY ALIGNED UNITY WORLD COORDINATE SYSTEM
                - Unity X = -ROS Y
                - Unity Y =  ROS Z
                - Unity Z =  ROS X

            ROS coordinate system:
                - x = forward
                - y = left
                - z = up
             
            Unity coordinate system:
                - x = right
                - y = up
                - z = forward

            Processing pipeline:

                FastLIO LiDAR pose
                -> LiDAR-to-glasses extrinsic
                -> glasses pose in ROS world
                -> ROS-to-Unity axis mapping
                -> ROS-world-to-Unity-world alignment
        */

        // --------------------------------------------------
        // 1. LIDAR POSE IN GRAVITY-ALIGNED ROS WORLD
        // --------------------------------------------------

        // FastLIO provides the position and orientation of the LiDAR
        // relative to the gravity-aligned ROS world.
        Quaternion currentLidarRosOrientation = currentOdometry.GetRosOrientation();
        Vector3 currentLidarRosPosition = currentOdometry.GetRosPose();


        // --------------------------------------------------
        // 2. LIDAR -> GLASSES EXTRINSIC TRANSFORMATION
        // --------------------------------------------------

        // glassesPositionInLidar is the fixed physical offset from the
        // LiDAR origin to the glasses origin, expressed in LiDAR coordinates.
        Vector3 rotatedGlassesOffset = RotateRosVectorByYaw(currentLidarRosOrientation, glassesPositionInLidar);
        Vector3 currentGlassesRosPosition = currentLidarRosPosition + rotatedGlassesOffset;       
        Quaternion currentGlassesRosOrientation = currentLidarRosOrientation * glassesRotationInLidar;                            // R_G = R_L * R_LG

        // --------------------------------------------------
        // 3. ROS AXES -> UNITY AXES    
        // --------------------------------------------------
        Vector3 rosForward = currentGlassesRosOrientation * Vector3.right;   // ROS X
        Vector3 rosUp = currentGlassesRosOrientation * Vector3.forward;      // ROS Z

        Vector3 unityForward =new Vector3(-rosForward.y, rosForward.z, rosForward.x);
        Vector3 unityUp = new Vector3(-rosUp.y, rosUp.z, rosUp.x);
        
        // Reconstruct the glasses orientation using Unity's coordinate convention.
        Quaternion mappedRosRotation = Quaternion.LookRotation(unityForward.normalized, unityUp.normalized);


        // --------------------------------------------------
        // 4. INITIAL ROS WORLD -> UNITY WORLD ALIGNMENT
        // --------------------------------------------------

        // pose and orientation of glasses in ROS FRAME
        // pose and orientation of glasses in Unity Frame
        if (!alignmentInitialized)
        {


            // --------------------------------------------------
            // 4.1 UNITY REFERENCE POSE
            // --------------------------------------------------
            // !!!!unity camera pose at fast lio session start!!!!
            unityCameraPositionAtStart = unityCamera.position;

            // !!!!unity camera orientation at fast lio session start!!!!
            // take only yaw, remove roll and pitch
            unityCameraRotationAtStart = GetYawRotation(unityCamera.rotation);



            // --------------------------------------------------
            // 4.2 ROS REFERENCE POSE
            // --------------------------------------------------
            initialRosPosition = currentGlassesRosPosition;
            Vector3 mappedInitialRosPosition = new Vector3(-initialRosPosition.y, initialRosPosition.z, initialRosPosition.x);


            // At this moment, ROS and Unity both describe the pose of the AR glasses.
            //
            // ROS provides: glasses pose in the gravity-aligned ROS world
            // Unity provides: camera pose in the Unity world
            //
            // These two corresponding poses are used to determinethe rigid transformation:
            // p_Unity = R * p_ROS + t



            // --------------------------------------------------
            // 4.3 ROTATION PART OF ROS -> UNITY TRANSFORMATION
            // --------------------------------------------------

            // glasses forward direction in ROS,
            // already mapped to Unity axes
            Vector3 mappedRosForward = unityForward;

            // yaw only
            mappedRosForward.y = 0.0f;

            if (mappedRosForward.sqrMagnitude < 0.0001f)
            {
                Debug.LogError("Mapped ROS forward direction is invalid.");
                return;
            }

            mappedRosForward.Normalize();


            // Unity camera forward direction
            Vector3 unityCameraForward = unityCamera.forward;

            // yaw only
            unityCameraForward.y = 0.0f;

            if (unityCameraForward.sqrMagnitude < 0.0001f)
            {
                Debug.LogError("Unity camera forward direction is invalid.");
                return;
            }

            unityCameraForward.Normalize();


            // align ROS forward with Unity camera forward
            rosToUnityAlignment = Quaternion.FromToRotation(
                mappedRosForward,
                unityCameraForward
            );

            worldAnchor.rotation = rosToUnityAlignment;
            anchorRotationAtStart = worldAnchor.rotation;


            // --------------------------------------------------
            // 4.4 TRANSLATION PART OF ROS -> UNITY TRANSFORMATION
            // --------------------------------------------------

            // p_Unity = R * p_ROS + t
            // t = p_Unity - R * p_ROS
            worldAnchor.position = unityCameraPositionAtStart - rosToUnityAlignment * mappedInitialRosPosition;
            anchorPositionAtStart = worldAnchor.position;

            waitingForFirstSessionPose = false;
            alignmentInitialized = true;

            return;
        }


        // --------------------------------------------------
        // 5. TRACK TRANSLATION RELATIVE TO INITIAL ROS POSE
        // --------------------------------------------------

        // Calculate how far the glasses have moved in the gravity-aligned ROS world since calibration.
        Vector3 rosTranslation = currentGlassesRosPosition - initialRosPosition;

        // Express the ROS translation using Unity's axis convention.
        Vector3 mappedTranslation = new Vector3(-rosTranslation.y, rosTranslation.z, rosTranslation.x);

        // Rotate the mapped translation into the aligned Unity world.
        Vector3 alignedUnityTranslation = rosToUnityAlignment * mappedTranslation;

        // Move the ROS visualization world opposite to the tracked
        // glasses movement. The Unity camera itself is already moved
        // by the AR device's own tracking.
        worldAnchor.position = anchorPositionAtStart - alignedUnityTranslation;

        // Keep the ROS -> Unity rotational alignment fixed after calibration.
        worldAnchor.rotation = anchorRotationAtStart;
    }


    // --------------------------------------------------
    // UDP RECEIVER
    // --------------------------------------------------

    /**
        Creates the UDP client and starts the background thread
        used for receiving odometry data.
    */
    private void StartOdometryUdpReceiver()
    {
        try
        {
            odometryUdpClient = new UdpClient(odometryUdpPort);
            odometryUdpRunning = true;

            odometryUdpThread = new Thread(OdometryUdpLoop) {
                IsBackground = true,
                Name = "Odometry UDP Receiver"
            };

            odometryUdpThread.Start();

            Debug.Log($"Odometry UDP receiver started on port {odometryUdpPort}.");
        }
        catch (Exception exception)
        {
            Debug.LogError($"Could not start odometry UDP receiver:{exception}");
        }
    }


    /**
        Continuously receives binary odometry packets via UDP,
        converts them into ROS position and orientation values
        and forwards them for processing.
    */
    private void OdometryUdpLoop()
    {
        IPEndPoint remoteEndPoint = new IPEndPoint(IPAddress.Any, 0);

        while (odometryUdpRunning)
        {
            try
            {
                byte[] data = odometryUdpClient.Receive(ref remoteEndPoint);

                /**
                    Python:
                    struct.pack("<7fd", ...)
                
                    7 floats = 28 bytes
                    1 double = 8 bytes
                    Total = 36 bytes
                */

                // udp packet with no odometry cells
                if (data == null || data.Length != 36)
                {
                    continue;
                }

                float x = BitConverter.ToSingle(data, 0);
                float y = BitConverter.ToSingle(data, 4);
                float z = BitConverter.ToSingle(data, 8);

                float qx = BitConverter.ToSingle(data, 12);
                float qy = BitConverter.ToSingle(data, 16);
                float qz = BitConverter.ToSingle(data, 20);
                float qw = BitConverter.ToSingle(data, 24);

                double timestamp = BitConverter.ToDouble(data, 28);

                // save latest odometry
                if (!waitingForFirstSessionPose && !alignmentInitialized)
                {
                    continue;
                }

                OdometryDTO odometry = new OdometryDTO(new Vector3(x, y, z), new Quaternion(qx, qy, qz, qw));

                lock (odometryLock)
                {
                    latestOdometry = odometry;
                    hasNewOdometry = true;
                }
            }
            catch (Exception exception)
            {
                if (odometryUdpRunning)
                {
                    Debug.LogError($"Odometry UDP receiver error: {exception}");
                }
            }
        }
    }




    // --------------------------------------------------
    // START BUTTON
    // --------------------------------------------------

    /**
        Extracts the yaw rotation from a quaternion while removing pitch and roll.
        Quaternion → direction vector → horizontal projection → new quaternion

        @param rotation The source rotation.
        @return A quaternion containing only the yaw rotation.
    */
    private static Quaternion GetYawRotation(Quaternion rotation)
    {
        Vector3 forward = rotation * Vector3.forward;
        forward.y = 0f;
        return Quaternion.LookRotation(forward.normalized, Vector3.up);

    }

    /** 
        Whenever Beam Pro sends "FASTLIO_READY:session_id", it starts the alignment on Unity Side.
        Setting waitingForFirstSessionPose true leads to the alignment start in LateUpdate().
    */
    public void OnFastLioReady(string sessionId)
    {
        activeFastLioSessionId = sessionId;
        ClearBufferedOdometry();

        waitingForFirstSessionPose = true; // start alignment between ros and unity

    
        Debug.Log(
            $"FastLIO session {activeFastLioSessionId} is ready. " +
            "Waiting for first fresh odometry pose."
        );
    }


    // --------------------------------------------------
    // CLEANUP
    // --------------------------------------------------


    /**
        Resets the complete odometry alignment state and restores
        the world anchor to its default transformation.
    */
    public void ResetTrackingOrigin()
    {
        waitingForFirstSessionPose = false;
        alignmentInitialized = false;
        activeFastLioSessionId = string.Empty;

        ClearBufferedOdometry();

        if (worldAnchor != null)
        {
            worldAnchor.position = Vector3.zero;
            worldAnchor.rotation = Quaternion.identity;
        }

        Debug.Log("Odometry coordinate alignment reset.");
    }

    /**
        Removes the currently buffered odometry DTO.
    */
    private void ClearBufferedOdometry()
    {
        lock (odometryLock)
        {
            latestOdometry = null;
            hasNewOdometry = false;
        }

        Debug.Log("Odometry Buffer cleared.");
    }

    /**
        Stops the UDP receiver, closes the UDP socket.
    */
    private void OnDestroy()
    {
        odometryUdpRunning = false;

        if (odometryUdpClient != null)
        {
            odometryUdpClient.Close();
            odometryUdpClient = null;
        }

        if (odometryUdpThread != null && odometryUdpThread.IsAlive)
        {
            odometryUdpThread.Join(500);
        }

        odometryUdpThread = null;
    }
}