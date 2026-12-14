using System;
using TMPro;
using UnityEngine;
using UnityEngine.UI;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

public class ServiceStatus : MonoBehaviour
{
    // ----------------------------------------------------
    // ROS
    // ----------------------------------------------------
    [Header("ROS")]
    [SerializeField]
    private string topicSystemStatus = "/system_status";
    private ROSConnection ros;

    // ----------------------------------------------------
    // SYSTEM STATUS TEXT
    // ----------------------------------------------------
    [Header("Status Text")]
    [SerializeField]
    private TMP_Text statusText;

    [SerializeField]
    private Color readyTextColor = Color.green;

    [SerializeField]
    private Color notReadyTextColor = Color.red;

    // ----------------------------------------------------
    // STATUS ICONS
    // ----------------------------------------------------
    [Header("Status Icons")]
    [SerializeField]
    private Image lidarIcon;

    [SerializeField]
    private Image hotspotIcon;

    [SerializeField]
    private Image rosIcon;

    // ----------------------------------------------------
    // CONNECTION SPRITES
    // ----------------------------------------------------
    [Header("Connection Sprites")]
    [SerializeField]
    private Sprite checkSprite;

    [SerializeField]
    private Sprite warningSprite;

    // ----------------------------------------------------
    // FPS
    // ----------------------------------------------------
    [Header("FPS Text")]
    [SerializeField]
    private TMP_Text fpsText;

    // ----------------------------------------------------
    // CURRENT SYSTEM STATE
    // ----------------------------------------------------

    private float systemStatusTimeout = 3f;
    private float lastSystemStatusTime = -1f;
    private bool receivedSystemStatus;          // has ever received a system status message?
    private volatile bool hasReceivedStatus;    // has lately received a system status message?
    private SystemStatus latestStatus = new SystemStatus();
    private readonly object systemStatusLock = new object();



    /**
        Initializes the ROS connection and subscribes to the system status topic.
    */
    private void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.Subscribe<StringMsg>(topicSystemStatus, SystemStatusCallback);
    }

    /**
        Updates the system status UI using the latest received ROS status.
        Displays connection errors, service states and the current processing FPS.
    */
    private void Update()
    {

        if (!IsSystemAvailable())
        {
            SetStatusDisplay("ROS CONNECTION LOST...", false);
            SetAllToWarning();
            SetFps(0f);
            return;
        }
    

        // get latest system status
        SystemStatus currentStatus;

        lock (systemStatusLock)
        {
            if (!hasReceivedStatus)
            {
                return;
            }

            currentStatus = latestStatus;
            hasReceivedStatus = false;
        }

        // process current status notification
        bool systemReady = currentStatus.IsReady();
        if (systemReady)
        {
            SetStatusDisplay("SYSTEM READY", true);
        }
        else
        {
            SetStatusDisplay(BuildConnectionText(currentStatus), false);
        }

        SetStatus(lidarIcon, currentStatus.GetLidarStatus());
        SetStatus(hotspotIcon, currentStatus.GetHotspotStatus());
        SetStatus(rosIcon, currentStatus.GetTcpStatus());
        SetFps(currentStatus.GetFps());
    }


    /**
        Receives a system status message from ROS, parses the contained JSON
        and stores the latest system state in a thread-safe manner.
    */
    private void SystemStatusCallback(StringMsg msg)
    {
        if (msg == null || string.IsNullOrWhiteSpace(msg.data))
        {
            return;
        }

        try
        {
            SystemStatus parsedStatus = JsonUtility.FromJson<SystemStatus>(msg.data);

            if (parsedStatus == null)
            {
                return;
            }

            lock (systemStatusLock)
            {
                latestStatus = parsedStatus;
                hasReceivedStatus = true;
            }

            receivedSystemStatus = true;
            lastSystemStatusTime = Time.unscaledTime;
        }
        catch (Exception exception)
        {
            Debug.LogError(
                "System status could not be parsed.\n" +
                $"JSON: {msg.data}\n" +
                $"Error: {exception.Message}"
            );
        }
    }

    /**
        Returns whether the complete system is currently available.
        The system is only considered available if a recent system status
        was received and all required services are ready.

        @return True if the system is available, otherwise false.
    */
    public bool IsSystemAvailable()
    {   
        // check if ros connection alive
        if (ros == null || ros.HasConnectionError)
        {
            return false;
        }

        if (!receivedSystemStatus)
        {
            return false;
        }

        float timeSinceLastStatus = Time.unscaledTime - lastSystemStatusTime;

        if (timeSinceLastStatus > systemStatusTimeout)
        {
            return false;
        }

        lock (systemStatusLock)
        {
            return latestStatus != null && latestStatus.IsReady();
        }
    }


    /**
        Determines the status message that should be displayed based on
        the currently unavailable system connections.

        @param currentStatus Current system status received from ROS.
        @return Status message describing the required connection action.
    */
    private string BuildConnectionText(
        SystemStatus currentStatus
    )
    {
        int missingConnections = 0;

        if (!currentStatus.GetLidarStatus())
        {
            missingConnections++;
        }

        if (!currentStatus.GetHotspotStatus())
        {
            missingConnections++;
        }

        if (!currentStatus.GetTcpStatus())
        {
            missingConnections++;
        }

        if (missingConnections > 1)
        {
            return "CONNECTING...";
        }

        if (!currentStatus.GetLidarStatus())
        {
            return "CONNECT LIDAR";
        }

        if (!currentStatus.GetHotspotStatus())
        {
            return "CONNECT HOTSPOT";
        }

        if (!currentStatus.GetTcpStatus())
        {
            return "CONNECT ROS2";
        }

        return "CONNECTING...";
    }


    /**
        Updates the main system status text and applies the corresponding
        color depending on whether the system is ready.

        @param text Text displayed in the status field.
        @param isReady True if the system is ready, otherwise false.
     */
    private void SetStatusDisplay(string text, bool isReady)
    {
        Color targetColor = isReady ? readyTextColor : notReadyTextColor;
        statusText.text = text;
        statusText.enableVertexGradient = false;
        statusText.overrideColorTags = true;
        statusText.color = targetColor;
    }

    /**
        Updates a connection status icon using either the connected
        or warning sprite.

        @param icon UI image representing the connection.
        @param connected True if the corresponding connection is available.
     */
    private void SetStatus(Image icon, bool connected)
    {
        icon.sprite = connected ? checkSprite : warningSprite;
    }


    /**
        Updates the displayed processing frame rate.
        @param fps Current processing frames per second.
    */
    private void SetFps(float fps)
    {
        fpsText.text = $"{fps:F0} FPS";
    }

    /**
        Sets all connection status icons to the warning state.
    */
    private void SetAllToWarning()
    {
        SetStatus(lidarIcon, false);
        SetStatus(hotspotIcon, false);
        SetStatus(rosIcon, false);
    }

    /**
        Unsubscribes from the ROS system status topic when this component
        is destroyed.
     */
    private void OnDestroy()
    {
        if (ros != null)
        {
            ros.Unsubscribe(topicSystemStatus);
        }
    }
}