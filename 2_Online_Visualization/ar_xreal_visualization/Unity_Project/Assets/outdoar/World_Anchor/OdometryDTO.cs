using System;
using UnityEngine;

/**
    This class represents a transfer object used to store 
    the position and orientation received from a ROS odometry message.

    !!Position and Orientation are in GRAVITY ALIGNED FAST LIO WORLD COORDINATE SYSTEM!!
*/
[Serializable]
public class OdometryDTO
{
    private Vector3 rosPose;
    private Quaternion rosOrientation;

    public OdometryDTO(Vector3 rosPose, Quaternion rosOrientation)
    {
        this.rosPose = rosPose;
        this.rosOrientation = rosOrientation;
    }

    //---------------------------------------------
    // Getter
    //---------------------------------------------
    public Vector3 GetRosPose()
    {
        return rosPose;
    }

    public Quaternion GetRosOrientation()
    {
        return rosOrientation;
    }

    //---------------------------------------------
    // Setter
    //---------------------------------------------
    public void SetRosPose(Vector3 rosPose)
    {
        this.rosPose = rosPose;
    }

    public void SetRosOrientation(Quaternion rosOrientation)
    {
        this.rosOrientation = rosOrientation;
    }

}