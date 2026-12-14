using System;
using UnityEngine;


/**
    Represents a single trajectory candidate received from the pathfinding system (one path).
    A candidate can be marked as the best path, the currently active path,
    or both at the same time.
*/
[Serializable]
public class Candidate
{
    // Indicates whether this candidate is the best path according to the pathfinding cost function.
    [SerializeField]
    private bool is_best;

    // Indicates whether this candidate is currently considered the active path.
    [SerializeField]
    private bool is_active;

    // Contains the ordered points forming the trajectory candidate.
    [SerializeField]
    private PointData[] path;


    //---------------------------------------------
    // Getter
    //---------------------------------------------

    /**
        Returns whether this candidate is the best path according to the pathfinding cost function.
    */
    public bool IsBest()
    {
        return is_best;
    }

    /**
        Returns whether this candidate is currently considered the active path.
    */
    public bool IsActive()
    {
        return is_active;
    }

    //---------------------------------------------

    /**
        Returns the ordered trajectory points of this candidate.
    */
    public PointData[] GetPath()
    {
        return path;
    }
}


[Serializable]
public class PointData
{
    [SerializeField]
    private int index;

    [SerializeField]
    private float x_pose;

    [SerializeField]
    private float y_pose;

    [SerializeField]
    private float z_pose;


    //---------------------------------------------
    // Getter
    //---------------------------------------------

    /**
        Returns the index of the DTM leaf represented by this trajectory point.
    */
    public int GetIndex()
    {
        return index;
    }


    /**
        Returns the X position in the gravity-aligned FastLIO world coordinate system.
    */
    public float GetXPose()
    {
        return x_pose;
    }


    /**
        Returns the Y position in the gravity-aligned FastLIO world coordinate system.
    */
    public float GetYPose()
    {
        return y_pose;
    }


    /**
        Returns the Z position in the gravity-aligned FastLIO world coordinate system.
    */
    public float GetZPose()
    {
        return z_pose;
    }
}