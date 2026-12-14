using System;
using UnityEngine;

/**
    This class represents a transfer object and contains
    the lastest scanned grid cells [GridCellDTO].
*/
[Serializable]
public class GridDTO
{

    // only for e2e latency measure
    [SerializeField]
    private int frame_id;

    [SerializeField]
    private GridCellDTO[] cells;

    //---------------------------------------------
    // Getter
    //---------------------------------------------
    /**
        Returns all cells.
    */
    public GridCellDTO[] GetGridCellDTO()
    {
        return cells;
    }

    //---------------------------------------------
    // Getter
    //---------------------------------------------
    /**
        Returns frame_id.
    */
    public int GetFrameId()
    {
        return frame_id;
    }


}






