#ifndef _Maps_ObstacleDetection_H
#define _Maps_ObstacleDetection_H

#include "maps.hpp"

class MAPSObstacleDetection : public MAPSComponent
{
	MAPS_COMPONENT_STANDARD_HEADER_CODE(MAPSObstacleDetection)
private:
	float m_halfWidth;
	float m_distMin;
	float m_distMax;
	float m_heightMin;
	float m_heightMax;
	int   m_threshold;
	int   m_pointStride;  
	bool  m_firstFrame;
	MAPSTimestamp m_lastDetectionTime;
	bool          m_holdActive;

	int CountPointsInZone(MAPSIOElt* eltCloud);
};

#endif