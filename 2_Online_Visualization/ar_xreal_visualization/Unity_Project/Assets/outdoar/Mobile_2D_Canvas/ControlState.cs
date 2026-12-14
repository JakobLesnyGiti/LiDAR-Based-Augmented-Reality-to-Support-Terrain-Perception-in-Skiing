using System;
using TMPro;
using UnityEngine;
using UnityEngine.UI;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

public class ControlState : MonoBehaviour
{

    // --------------------------------------------------
    // SCREENSHOT
    // --------------------------------------------------

    [Header("Screenshot")]
    [SerializeField]
    private GameObject screenshot;

    // --------------------------------------------------
    // LINK MODE
    // --------------------------------------------------
    [SerializeField]
    private LinkModeScript linkModeScript;

    // --------------------------------------------------
    // CONNECTION MONITORING
    // --------------------------------------------------

    [Header("Service Status")]
    [SerializeField]
    private ServiceStatus serviceStatus;
    private bool wasSystemAvailable;

    // --------------------------------------------------
    // ODOMETRY
    // --------------------------------------------------

    [Header("Coordinate Alignment")]
    [SerializeField]
    private OdometryTracking odometryTracking;


    // --------------------------------------------------
    // ROS
    // --------------------------------------------------

    [Header("ROS Topics")]
    [SerializeField]
    private string topicRunSystem = "/run_system";
    private ROSConnection ros;


    // --------------------------------------------------
    // START PANEL
    // --------------------------------------------------

    [Header("Start Panel")]
    [SerializeField]
    private GameObject startPanel;
    
    [SerializeField]
    private TMP_Text startTitleText;

    [SerializeField]
    private TMP_Text startInfoMessage;

    [SerializeField]
    private Button startButton;

    [SerializeField]
    private string startTitle;

    [SerializeField]
    private string startMessage;

    // --------------------------------------------------
    // MODE PANEL
    // --------------------------------------------------

    [Header("Mode Panel")]
    [SerializeField]
    private GameObject modePanel;

    [SerializeField]
    private TMP_Text modeTitleText;

    [SerializeField]
    private TMP_Text modeInfoMessage;

    [SerializeField]
    private ModeScript modeScript;

    [SerializeField]
    private string modeTitle;

    [SerializeField]
    private string modeMessage;


    // --------------------------------------------------
    // UI STATE
    // --------------------------------------------------

    private enum UIState
    {
        Connecting,
        Start,
        ModeSelection
    }

    private UIState currentState = UIState.Connecting;
    private UIState previousActiveState = UIState.Start;

    // UI is reset when receiving new boot id
    private string lastRaspiBootId;


    // --------------------------------------------------
    // TEXT SETTINGS
    // --------------------------------------------------

    [SerializeField]
    private Color normalMessageColor = new Color32(140, 140, 145, 255);

    [SerializeField]
    private Color connectingMessageColor = new Color32(220, 60, 60, 255);

    // --------------------------------------------------
    // UNITY LIFECYCLE
    // --------------------------------------------------

    /**
        Initializes the UI and ROS communication.
    */
    private void Start()
    {
        // ui init
        SetText(startTitleText, startTitle);
        SetText(modeTitleText, modeTitle);
        ShowStartPanel();

        startButton.interactable = false;

        // ros init
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<StringMsg>(topicRunSystem);
        ros.Subscribe<StringMsg>(topicRunSystem, RunSystemCallback);

    }

    /**
        Initializes the UI and ROS communication.
    */
    private void RunSystemCallback(StringMsg msg)
    {
        if (msg == null || string.IsNullOrWhiteSpace(msg.data))
        {
            return;
        }

        string command = msg.data.Trim();


        /** if raspi sends RASPI_READY:raspi_boot_session_id,
            this means that reboot happened and we have to reset everthing.

            Two possbile scenarios why raspi neeeds to send command as heartbeat:
                1.) if no id saved before, this means that unity started new 
                (without heartbeat, this would not be possible ) --> restart
                2.) if raspi reboots, this means he sends new id --> restart
        */
        if (command.StartsWith("RASPI_READY:", StringComparison.Ordinal))
        {
            string bootId = GetCommandValue(command);

            if (string.IsNullOrWhiteSpace(bootId))
            {
                return;
            }

            // Ignore repeated heartbeat with same boot ID.
            if (string.Equals(bootId, lastRaspiBootId, StringComparison.Ordinal))
            {
                return;
            }

            lastRaspiBootId = bootId;
            Debug.Log($"New Raspberry Pi boot detected: {bootId}, Raspi sends heartbeat {bootId}");
            ResetAfterRaspiBoot();

            return;
        }

        // if raspi sends FASTLIO_READY:fastlio_session_id 
        if (command.StartsWith("FASTLIO_READY:", StringComparison.Ordinal))
        {
            string sessionId = GetCommandValue(command);
            odometryTracking.OnFastLioReady(sessionId);
            return;
        }

    }


    // --------------------------------------------------
    // UPDATE
    // --------------------------------------------------

    /**
        Monitors changes in the system connection state and updates interaction accordingly.
    */  
    private void Update()
    {
        bool systemAvailable = serviceStatus.IsSystemAvailable();

        // if no connection change 
        if (systemAvailable == wasSystemAvailable)
        {
            return;
        }

        // becomes available again
        // not used when raspi reboots - only for short connection lost
        if (systemAvailable)
        {
            SetState(previousActiveState);
        }
        else
        {
            if (currentState != UIState.Connecting)
            {
                previousActiveState = currentState;
            }
            SetState(UIState.Connecting);
        }

        wasSystemAvailable = systemAvailable;
    }

    /**
        Publishes a start request to the Raspberry Pi and switches to the mode selection state.
    */
    public void OnStartButtonPressed()
    {

        if (!serviceStatus.IsSystemAvailable())
        {
            SetState(UIState.Connecting);
            modeScript.SetConnectionAvailable(false);
            linkModeScript.SetConnectionAvailable(false);

            return;
        }

        try
        {
            ros.Publish(topicRunSystem, new StringMsg("START_REQUEST"));
            Debug.Log("Published START_REQUEST to Raspberry Pi.");
        }
        catch (Exception exception)
        {
            Debug.LogWarning("System start command could not be sent: " + exception.Message);
        }

        SetState(UIState.ModeSelection);
    }


    // --------------------------------------------------
    // STATE MANAGEMENT
    // --------------------------------------------------

    /**
        Changes the current UI state and applies the corresponding UI configuration.
    */
    private void SetState(UIState newState)
    {
        currentState = newState;

        switch (currentState)
        {
            case UIState.Connecting:
                // deactivates the buttons of start / mode selection
                startButton.interactable = false;
                modeScript.SetConnectionAvailable(false);
                linkModeScript.SetConnectionAvailable(false);
                break;

            case UIState.Start:
                ApplyStartState();
                break;

            case UIState.ModeSelection:
                ApplyModeSelectionState();
                break;
        }

        Debug.Log($"UI state changed to: {currentState}");
    }


    /**
        Displays and configures the start panel according to the current system availability.
    */
    private void ApplyStartState()
    {

        ShowStartPanel();
        screenshot.SetActive(false);
        SetText(startInfoMessage, startMessage, normalMessageColor);

        bool available = serviceStatus.IsSystemAvailable();

        startButton.interactable = available;

        modeScript.SetConnectionAvailable(available);

        linkModeScript.SetConnectionAvailable(available);
        
    }

    /**
        Displays and configures the mode selection panel according to the current system availability.
    */
    private void ApplyModeSelectionState()
    {
        ShowModePanel();
        screenshot.SetActive(true);

        SetText(modeInfoMessage, modeMessage, normalMessageColor);

        bool available = serviceStatus.IsSystemAvailable();

        modeScript.SetConnectionAvailable(available);
        linkModeScript.SetConnectionAvailable(available);
    }

    /**
        Displays and configures the mode selection panel according to the current system availability.
    */
    private static string GetCommandValue(string command)
    {
        int separatorIndex = command.IndexOf(':');

        if (separatorIndex < 0 || separatorIndex >= command.Length - 1)
        {
            return string.Empty;
        }

        return command.Substring(separatorIndex + 1);
    }

    /**
        Resets odometry tracking, mode selection, and UI state after a new Raspberry Pi boot is detected.
    */
    private void ResetAfterRaspiBoot()
    {
        
        odometryTracking.ResetTrackingOrigin();
        Debug.Log("Raspberry Pi restarted. Resetting Unity to Start view.");

        modeScript.ResetToInitialMode();

        previousActiveState = UIState.Start;
        SetState(UIState.Start);
        wasSystemAvailable = serviceStatus.IsSystemAvailable();
        
        Debug.Log("Unity UI reset to Start panel.");
    }



    // --------------------------------------------------
    // PANEL VISIBILITY
    // --------------------------------------------------

    /**
        Displays the start panel and hides the mode selection panel.
    */
    private void ShowStartPanel()
    {
        startPanel.SetActive(true);
        modePanel.SetActive(false);
        screenshot.SetActive(false);
    }

    /**
        Displays the mode selection panel and hides the start panel.
    */
    private void ShowModePanel()
    {
        startPanel.SetActive(false);
        modePanel.SetActive(true);
        screenshot.SetActive(true);
    }

    // --------------------------------------------------
    // TEXT HELPERS
    // --------------------------------------------------

    /**
        Displays the mode selection panel and hides the start panel.
    */
    private void SetText(TMP_Text textComponent, string value)
    {
        if (textComponent == null)
        {
            return;
        }

        textComponent.text = value;
    }

    /**
        Assigns the specified text value and color to a TextMeshPro component.
    */
    private void SetText(TMP_Text textComponent, string value, Color color)
    {
        if (textComponent == null)
        {
            return;
        }

        textComponent.text = value;
        textComponent.color = color;
    }

    /**
        Assigns the specified text value and color to a TextMeshPro component.
    */
    private void OnDestroy()
    {
        if (ros == null)
        {
            return;
        }

        ros.Unsubscribe(topicRunSystem);
    }
}