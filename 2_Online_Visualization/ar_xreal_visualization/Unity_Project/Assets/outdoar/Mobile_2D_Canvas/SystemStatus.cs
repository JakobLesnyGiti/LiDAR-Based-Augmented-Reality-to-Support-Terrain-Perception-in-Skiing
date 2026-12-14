using Unity;
using UnityEngine;

/**
    This class is used to transfer (DTO) and store the 
    latest state of the system, including the connectivity 
    status of all required components and the current processing frame rate.
 */
[System.Serializable]
public class SystemStatus
{
    [SerializeField]
    private bool lidar;
    
    [SerializeField]
    private bool hotspot;

    [SerializeField]
    private bool tcp;

    [SerializeField]
    private float fps;


    /**
        This method returns the system status
    */
    public bool IsReady()
    {
        return lidar && hotspot && tcp;
    }

    // --------------------------------------------------
    // Getter Methods
    // --------------------------------------------------

    public bool GetLidarStatus()
    {
        return lidar;
    }
    public bool GetHotspotStatus()
    {
        return hotspot;
    }
    public bool GetTcpStatus()
    {
        return tcp;
    }
    public float GetFps()
    {
        return fps;
    }
}