using System;
using System.Collections;
using TMPro;
using UnityEngine;
using UnityEngine.UI;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

/**
    Current connection: Ethernet

    Protocol:
    1. User presses HOTSPOT.
    2. Toggle/button is disabled.
    3. Unity sends /link_mode = HOTSPOT using the existing Ethernet TCP connection.
    4. Raspberry Pi internally switches to HOTSPOT.
    5. Raspberry Pi searches for the Beam Pro via wlan0.
    6. Raspberry Pi sends UDP discovery messages over the new connection.

    7a. Unity receives a discovery message from a new Raspberry Pi IP within, for example, 3 seconds:
    - Switch successful
    - Disconnect the old TCP connection
    - Connect to the new IP
    - Enable the toggle/button again

    7b. No discovery message is received within 3 seconds:
    - Switch failed
    - Do not disconnect the old TCP connection
    - Send /link_mode = ETHERNET back to the Raspberry Pi
    - Raspberry Pi switches back to Ethernet
    - Reset the toggle to ETHERNET
    - Enable the toggle/button again

*/

public class LinkModeScript : MonoBehaviour
{
    // --------------------------------------------------
    // STATE
    // --------------------------------------------------

    private bool useEthernet = true;
    private bool connectionAvailable = false;

    private bool switchInProgress = false;
    private bool previousUseEthernet;

    private Coroutine switchTimeoutCoroutine;

    // --------------------------------------------------
    // DISCOVERY
    // --------------------------------------------------

    [Header("Discovery")]
    [SerializeField]
    private RosTcpViaUdpDiscovery rosTcpDiscovery;

    [SerializeField]
    private float linkSwitchTimeoutSeconds = 3.0f;

    // --------------------------------------------------
    // ROS
    // --------------------------------------------------

    [Header("ROS")]
    [SerializeField]
    private string topicLinkMode = "/link_mode"; // for continous communication

    // needed when rapsi starts with mode AUTO, so that toogle is correct in the beginning
    [SerializeField]
    private string topicCurrentLinkMode = "/current_link_mode"; // for 

    private ROSConnection ros;

    // --------------------------------------------------
    // UI
    // --------------------------------------------------

    [Header("UI")]
    [SerializeField]
    private Toggle ethernetToggle;

    [SerializeField]
    private RectTransform knob;

    [SerializeField]
    private TMP_Text hotspotText;

    [SerializeField]
    private TMP_Text ethernetText;

    private float knobLeftX = -90f;
    private float knobRightX = 90f;

    // --------------------------------------------------
    // UNITY LIFECYCLE
    // --------------------------------------------------

    private void Awake()
    {
        ros = ROSConnection.GetOrCreateInstance();

        ros.RegisterPublisher<StringMsg>(topicLinkMode);
        ros.Subscribe<StringMsg>(topicCurrentLinkMode, CurrentLinkModeCallback);

        useEthernet = true;

        ethernetToggle.SetIsOnWithoutNotify(
            useEthernet
        );

        UpdateSwitchVisuals();
        UpdateToggleInteractability();
    }

    private void Start()
    {
        rosTcpDiscovery.LinkSwitchSucceeded +=
            OnLinkSwitchSucceeded;
    }

    private void OnDestroy()
    {
        if (rosTcpDiscovery != null)
        {
            rosTcpDiscovery.LinkSwitchSucceeded -=
                OnLinkSwitchSucceeded;
        }
    }

    // --------------------------------------------------
    // CONNECTION STATE
    // --------------------------------------------------

    private void CurrentLinkModeCallback(StringMsg msg)
    {
        if (msg == null || string.IsNullOrWhiteSpace(msg.data))
        {
            return;
        }

        string mode = msg.data.Trim().ToUpper();

        if (mode == "ETHERNET")
        {
            useEthernet = true;
        }
        else if (mode == "HOTSPOT")
        {
            useEthernet = false;
        }
        else
        {
            return;
        }

        ethernetToggle.SetIsOnWithoutNotify(useEthernet);
        UpdateSwitchVisuals();

        Debug.Log(
            $"Actual link mode received from Raspberry Pi: {mode}"
        );
    }

    public void SetConnectionAvailable(bool available)
    {
        bool wasConnected = connectionAvailable;

        connectionAvailable = available;

        if (!wasConnected && connectionAvailable)
        {
            PublishCurrentLinkMode();
        }

        UpdateToggleInteractability();
    }

    // --------------------------------------------------
    // LINK SELECTION
    // --------------------------------------------------

    public void SetEthernet(bool enabled)
    {
        // Ignore interaction while switching
        if (switchInProgress)
        {
            ethernetToggle.SetIsOnWithoutNotify(
                useEthernet
            );

            return;
        }

        // Nothing changed
        if (useEthernet == enabled)
        {
            return;
        }

        // We need the current TCP connection to tell
        // the Raspberry Pi to try another link.
        if (!connectionAvailable)
        {
            ethernetToggle.SetIsOnWithoutNotify(
                useEthernet
            );

            Debug.LogWarning(
                "Cannot switch link mode because no connection is available."
            );

            return;
        }

        // Remember current working mode in case
        // the new connection cannot be established.
        previousUseEthernet = useEthernet;

        switchInProgress = true;

        // Show requested mode in UI
        useEthernet = enabled;

        ethernetToggle.SetIsOnWithoutNotify(
            useEthernet
        );

        UpdateSwitchVisuals();
        UpdateToggleInteractability();

        /*
            IMPORTANT:
            Start waiting BEFORE publishing /link_mode.

            Therefore a UDP discovery packet from the new
            connection cannot accidentally be processed as
            a normal discovery packet.
        */
        rosTcpDiscovery.BeginLinkSwitch();

        // Tell Raspi to try the requested connection.
        // Existing TCP connection stays alive!
        PublishCurrentLinkMode();

        // Start timeout
        switchTimeoutCoroutine =
            StartCoroutine(LinkSwitchTimeout());

        Debug.Log(
            $"Trying to switch link mode to " +
            $"{(useEthernet ? "ETHERNET" : "HOTSPOT")}"
        );
    }

    // --------------------------------------------------
    // LINK SWITCH RESULT
    // --------------------------------------------------

    private void OnLinkSwitchSucceeded(string newIpAddress)
    {
        if (!switchInProgress)
        {
            return;
        }

        if (switchTimeoutCoroutine != null)
        {
            StopCoroutine(
                switchTimeoutCoroutine
            );

            switchTimeoutCoroutine = null;
        }

        switchInProgress = false;

        UpdateToggleInteractability();

        Debug.Log(
            $"Link switch successful. " +
            $"New Raspberry Pi IP: {newIpAddress}"
        );
    }

    private IEnumerator LinkSwitchTimeout()
    {
        yield return new WaitForSeconds(
            linkSwitchTimeoutSeconds
        );

        switchTimeoutCoroutine = null;

        if (!switchInProgress)
        {
            yield break;
        }

        Debug.LogWarning(
            "New link was not discovered. " +
            "Returning to previous link mode."
        );

        // Stop waiting for a new discovery IP.
        rosTcpDiscovery.CancelLinkSwitch();

        // Restore previous working mode locally.
        useEthernet = previousUseEthernet;

        ethernetToggle.SetIsOnWithoutNotify(
            useEthernet
        );

        UpdateSwitchVisuals();

        /*
            VERY IMPORTANT:
            Old TCP connection was never disconnected.

            Therefore we can still tell the Raspi to
            return to the previous mode.
        */
        PublishCurrentLinkMode();

        switchInProgress = false;

        UpdateToggleInteractability();
    }

    // --------------------------------------------------
    // ROS
    // --------------------------------------------------

    private void PublishCurrentLinkMode()
    {
        try
        {
            string mode =
                useEthernet
                    ? "ETHERNET"
                    : "HOTSPOT";

            ros.Publish(
                topicLinkMode,
                new StringMsg(mode)
            );

            Debug.Log(
                $"Published link mode: {mode}"
            );
        }
        catch (Exception exception)
        {
            Debug.LogWarning(
                $"Link mode could not be sent: " +
                $"{exception.Message}"
            );
        }
    }

    // --------------------------------------------------
    // INTERACTABILITY
    // --------------------------------------------------

    private void UpdateToggleInteractability()
    {
        ethernetToggle.interactable =
            connectionAvailable &&
            !switchInProgress;
    }

    // --------------------------------------------------
    // SWITCH VISUALS
    // --------------------------------------------------

    private void UpdateSwitchVisuals()
    {
        Vector2 position =
            knob.anchoredPosition;

        position.x =
            useEthernet
                ? knobRightX
                : knobLeftX;

        knob.anchoredPosition =
            position;

        hotspotText.fontStyle =
            useEthernet
                ? FontStyles.Normal
                : FontStyles.Bold;

        ethernetText.fontStyle =
            useEthernet
                ? FontStyles.Bold
                : FontStyles.Normal;
    }
}