using UnityEngine;

/**
    Prevents the Beam Pro from putting the application to sleep due to user inactivity.
    This keeps the application running even when there is no user interaction.
*/
public class KeepAppAlive : MonoBehaviour
{
    private void Awake()
    {
        Screen.sleepTimeout = SleepTimeout.NeverSleep;
        Application.runInBackground = true;
    }
}
