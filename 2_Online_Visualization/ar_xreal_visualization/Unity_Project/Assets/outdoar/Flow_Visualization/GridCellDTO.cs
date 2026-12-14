using System;
using UnityEngine;

/**
    This class represents a transfer object to represent 
    one grid cell. 
*/
[Serializable]
public class GridCellDTO
{   
    // to keep track over json packets
    // otherwise not able to smooth 
    [SerializeField]
    private string id;

    // the postion of the arrows 
    // received in GRAVITY ALIGNED FAST LIO WORLD COORDINATE SYSTEM
    [SerializeField]
    private float x_pose;

    [SerializeField]
    private float y_pose;

    [SerializeField]
    private float z_pose;

    // for the arrow orientation
    [SerializeField]
    private float direction_x;

    [SerializeField]
    private float direction_y;

    [SerializeField]
    private float direction_z;

    //---------------------------------------------
    // Getter
    //---------------------------------------------
    public string GetId()
    {
        return id;
    }

    //---------------------------------------------

    public float GetXPose()
    {
        return x_pose;
    }

    public float GetYPose()
    {
        return y_pose;
    }

    public float GetZPose()
    {
        return z_pose;
    }

    //---------------------------------------------

    public float GetXDirection()
    {
        return direction_x;
    }

    public float GetYDirection()
    {
        return direction_y;
    }

    public float GetZDirection()
    {
        return direction_z;
    }
    
}