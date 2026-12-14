using TMPro;
using UnityEngine;

public class FPSCounter : MonoBehaviour
{
    public TMP_Text fpsText;

    private int frameCount = 0;
    private float elapsedTime = 0f;

    void Update()
    {
        frameCount++;
        elapsedTime += Time.unscaledDeltaTime;

        // Average over 5 seconds
        if (elapsedTime >= 5f)
        {
            float actualFPS = frameCount / elapsedTime;

            float displayHz =
                (float)Screen.currentResolution.refreshRateRatio.value;

            fpsText.text =
                $"Actual FPS: {actualFPS:F1}\n" +
                $"Display Hz: {displayHz:F1}\n" +
                $"Target FPS: {Application.targetFrameRate}";

            frameCount = 0;
            elapsedTime = 0f;
        }
    }
}