using System;
using TMPro;
using UnityEngine;
using UnityEngine.UI;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;


public class ModeScript : MonoBehaviour
{
    // --------------------------------------------------
    // STATE
    // --------------------------------------------------

    private int currentMode = -1;
    private bool connectionAvailable = false;

    // --------------------------------------------------
    // ROS
    // --------------------------------------------------

    [Header("ROS")]
    [SerializeField]
    private string topicRunMode = "/run_mode";

    private ROSConnection ros;


    // --------------------------------------------------
    // VISUALIZATIONS
    // --------------------------------------------------

    [Header("Visualizer")]
    [SerializeField]
    private GridVisualizerScript gridVisualizer;

    [SerializeField]
    private PathVisualizerScript pathVisualizer;


    // --------------------------------------------------
    // MODE SETTINGS
    // --------------------------------------------------

    [Header("Mode Buttons")]
    [SerializeField]
    private ModeButtonVisual[] modeButtons;

        [Serializable]
    public class ModeButtonVisual
    {
        public Button button;
        public TMP_Text title;
    }


    [SerializeField]
    private Color selectedText = new Color32(45, 110, 245, 255);
    [SerializeField]
    private Color normalText = new Color32(30, 30, 35, 255);
    [SerializeField]
    private Color normalBackground = new Color32(255, 255, 255, 255);
    [SerializeField]
    private Color selectedBackground = new Color32(232, 240, 255, 255);
    [SerializeField]
    private Color normalHoverBackground = new Color32(245, 247, 250, 255);
    [SerializeField]
    private Color selectedHoverBackground = new Color32(218, 231, 255, 255);
    [SerializeField]
    private Color selectedOutline = new Color32(45, 110, 245, 255);


    // --------------------------------------------------
    // UNITY LIFECYCLE
    // --------------------------------------------------
    /**
        Initializes the ROS connection, registers the run mode publisher,
        sets the default mode and updates all UI and visualization states.
    */
    private void Awake()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<StringMsg>(topicRunMode);

        currentMode = 0;

        UpdateButtonVisuals();
        UpdateVisualizerObjects();
        UpdateButtonInteractability();
    }



    // --------------------------------------------------
    // EXTERNAL STATE CONTROL
    // --------------------------------------------------

    /**
        Updates the current ROS connection state.
        When a connection becomes available, the mode heartbeat is forced
        to publish the current mode on the next Update cycle.
    */
    public void SetConnectionAvailable(bool available)
    {
        bool wasConnected = connectionAvailable;
        connectionAvailable = available;

        if (!wasConnected && connectionAvailable)
        {
            PublishCurrentMode();
        }

        UpdateButtonInteractability();
    }


    /**
        Updates the interactability of all mode buttons.
        Buttons are enabled only when the connection and user interaction are available.
    */
    private void UpdateButtonInteractability()
    {

        bool interactable = connectionAvailable;

        foreach (ModeButtonVisual modeButton in modeButtons)
        {
            modeButton.button.interactable = interactable;  
        }
    }


    // --------------------------------------------------
    // MODE SELECTION
    // --------------------------------------------------
    /**
        Selects and stores the requested mode.
        Updates the button visuals and activates the corresponding visualizer.
    */
    public void SelectMode(int mode)
    {
        if (!connectionAvailable)
        {
            Debug.LogWarning("Mode selection is currently unavailable.");
            return;
        }

        currentMode = mode;

        PublishCurrentMode();

        UpdateButtonVisuals();
        UpdateVisualizerObjects();

        Debug.Log($"Selected mode: {currentMode}");
    }

    /**
        Publishes the currently selected mode to ROS.
    */
    private void PublishCurrentMode()
    {
        try
        {
            ros.Publish(topicRunMode, new StringMsg(currentMode.ToString()));
        }
        catch (Exception exception)
        {
            Debug.LogWarning($"Mode {currentMode} could not be sent: {exception.Message}");
        }
    }


    // --------------------------------------------------
    // VISUALIZER
    // --------------------------------------------------
    /**
        Updates the active visualizer according to the currently selected mode.
        Previous visualization data is cleared before the visualizers are activated or deactivated.
    */
    private void UpdateVisualizerObjects()
    {
        // current mode
        bool showGrid = currentMode == 1;
        bool showPath = currentMode == 2;

        // activate / deactivate grid
        gridVisualizer.ClearVisualization();
        gridVisualizer.gameObject.SetActive(showGrid);

        // activate / deactivate path
        pathVisualizer.ClearVisualization();
        pathVisualizer.gameObject.SetActive(showPath);
        
        Debug.Log($"Visualizer state: Grid={showGrid}, Path={showPath}");
    }


    // --------------------------------------------------
    // BUTTON VISUALS
    // --------------------------------------------------

    /**
        Updates the appearance of all mode buttons.
        The button corresponding to the current mode is displayed as selected.
    */
    private void UpdateButtonVisuals()
    {

        for (int i = 0; i < modeButtons.Length; i++)
        {
            ModeButtonVisual view = modeButtons[i];

            if (view?.button == null)
            {
                continue;
            }

            bool isSelected = i == currentMode;

            UpdateButtonColors(view.button, isSelected);
            UpdateButtonContent(view, isSelected);
            UpdateButtonOutline(view.button, isSelected);
        }
    }


    /**
        Updates the background colors of a mode button.
        Different colors are applied depending on whether the button is selected.
    */
    private void UpdateButtonColors(Button button, bool isSelected)
    {
        ColorBlock colors = button.colors;

        colors.normalColor = isSelected ? selectedBackground : normalBackground;
        colors.highlightedColor = isSelected ? selectedHoverBackground : normalHoverBackground;
        colors.selectedColor = isSelected ? selectedBackground : normalBackground;

        button.colors = colors;
    }

    /**
        Updates the text appearance of a mode button.
        The selected button uses the selected text color and a bold font style.
    */
    private void UpdateButtonContent(ModeButtonVisual view, bool isSelected)
    {
        view.title.color = isSelected ? selectedText : normalText;
        view.title.fontStyle = isSelected ? FontStyles.Bold : FontStyles.Normal;
    }

    /**
        Updates the outline of a mode button.
        The outline is enabled only for the currently selected button.
    */
    private void UpdateButtonOutline(Button button, bool isSelected)
    {
        Outline outline = button.GetComponent<Outline>();

        if (outline == null)
        {
            return;
        }

        outline.enabled = isSelected;
        outline.effectColor = selectedOutline;
        outline.effectDistance = new Vector2(2f, -2f);
        outline.useGraphicAlpha = true;
    }


    // --------------------------------------------------
    // RESET
    // --------------------------------------------------
    /**
        Resets the mode system to its initial state.
        The default mode is restored, interaction and connection states are disabled,
        and all UI and visualizer states are refreshed.
    */
    public void ResetToInitialMode()
    {
        connectionAvailable = false;
        currentMode = 0;

        UpdateButtonVisuals();
        UpdateVisualizerObjects();
        UpdateButtonInteractability();

        Debug.Log($"Mode reset to initial mode: 0");
    }
}