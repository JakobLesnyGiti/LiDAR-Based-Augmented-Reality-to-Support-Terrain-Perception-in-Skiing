using UnityEngine;
using System;
using System.Collections;
using System.IO;

/**
    This class is used to make screenshots of the rendered visualizations.
    Just press the screenshot button on the beam pro and in the Files/Images folder.
*/
public class ScreenshotManager : MonoBehaviour
{
    [SerializeField] private Camera glassesCamera;

    public void TakeScreenshot()
    {
        StartCoroutine(CaptureGlassesView());
    }

    private IEnumerator CaptureGlassesView()
    {
        yield return new WaitForEndOfFrame();

        int width = 1920;
        int height = 1080;

        RenderTexture rt = new RenderTexture(
            width,
            height,
            24,
            RenderTextureFormat.ARGB32
        );

        RenderTexture previousTarget = glassesCamera.targetTexture;
        RenderTexture previousActive = RenderTexture.active;

        glassesCamera.targetTexture = rt;

        glassesCamera.Render();

        RenderTexture.active = rt;

        Texture2D screenshot = new Texture2D(
            width,
            height,
            TextureFormat.RGB24,
            false
        );

        screenshot.ReadPixels(
            new Rect(0, 0, width, height),
            0,
            0
        );

        screenshot.Apply();

        glassesCamera.targetTexture = previousTarget;
        RenderTexture.active = previousActive;

        byte[] pngData = screenshot.EncodeToPNG();

        Destroy(rt);
        Destroy(screenshot);

        string fileName =
            $"Glasses_View_{DateTime.Now:yyyy-MM-dd_HH-mm-ss}.png";

#if UNITY_ANDROID && !UNITY_EDITOR
        SaveToAndroidPictures(pngData, fileName);
#else
        string path = Path.Combine(
            Application.persistentDataPath,
            fileName
        );

        File.WriteAllBytes(path, pngData);

        Debug.Log("Saved glasses screenshot: " + path);
#endif
    }

    private void SaveToAndroidPictures(byte[] pngData, string fileName)
    {
        try
        {
            using AndroidJavaClass unityPlayer =
                new AndroidJavaClass("com.unity3d.player.UnityPlayer");

            using AndroidJavaObject activity =
                unityPlayer.GetStatic<AndroidJavaObject>("currentActivity");

            using AndroidJavaObject resolver =
                activity.Call<AndroidJavaObject>("getContentResolver");

            using AndroidJavaClass mediaStoreImages =
                new AndroidJavaClass(
                    "android.provider.MediaStore$Images$Media"
                );

            AndroidJavaObject externalUri =
                mediaStoreImages.GetStatic<AndroidJavaObject>(
                    "EXTERNAL_CONTENT_URI"
                );

            using AndroidJavaObject values =
                new AndroidJavaObject("android.content.ContentValues");

            values.Call("put", "_display_name", fileName);
            values.Call("put", "mime_type", "image/png");
            values.Call(
                "put",
                "relative_path",
                "Pictures/AR_Visualization"
            );

            AndroidJavaObject uri =
                resolver.Call<AndroidJavaObject>(
                    "insert",
                    externalUri,
                    values
                );

            if (uri == null)
            {
                Debug.LogError("Could not create MediaStore entry.");
                return;
            }

            using AndroidJavaObject outputStream =
                resolver.Call<AndroidJavaObject>(
                    "openOutputStream",
                    uri
                );

            outputStream.Call("write", pngData);
            outputStream.Call("flush");
            outputStream.Call("close");

            Debug.Log(
                "Saved glasses screenshot: Pictures/AR_Visualization/" +
                fileName
            );
        }
        catch (Exception e)
        {
            Debug.LogError("Screenshot save failed: " + e);
        }
    }
}