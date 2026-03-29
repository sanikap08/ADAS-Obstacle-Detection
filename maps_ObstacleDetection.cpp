#include "maps_ObstacleDetection.h"
#include <cstring>

MAPS_BEGIN_INPUTS_DEFINITION(MAPSObstacleDetection)
MAPS_INPUT("pointcloud", MAPS::FilterAny, MAPS::FifoReader)
MAPS_INPUT("threshold", MAPS::FilterAny, MAPS::SamplingReader)
MAPS_END_INPUTS_DEFINITION

MAPS_BEGIN_OUTPUTS_DEFINITION(MAPSObstacleDetection)
MAPS_OUTPUT("detection", MAPS::Integer32, NULL, NULL, 1)
MAPS_END_OUTPUTS_DEFINITION

MAPS_BEGIN_PROPERTIES_DEFINITION(MAPSObstacleDetection)
MAPS_PROPERTY("ZoneWidth", 3.5, false, false)
MAPS_PROPERTY("ZoneDistMin", 0.5, false, false)
MAPS_PROPERTY("ZoneDistMax", 30.0, false, false)
MAPS_PROPERTY("ZoneHeightMin", -1.5, false, false)
MAPS_PROPERTY("ZoneHeightMax", 1.0, false, false)
MAPS_PROPERTY("PointStride", 5, false, false)
MAPS_END_PROPERTIES_DEFINITION

MAPS_BEGIN_ACTIONS_DEFINITION(MAPSObstacleDetection)
MAPS_END_ACTIONS_DEFINITION

MAPS_COMPONENT_DEFINITION(MAPSObstacleDetection, "ObstacleDetection", "1.0", 128,
	MAPS::Threaded, MAPS::Threaded,
	-1, -1, -1, -1)

	void MAPSObstacleDetection::Birth()
{
	m_halfWidth = (float)(GetFloatProperty("ZoneWidth") / 2.0);
	m_distMin = (float)GetFloatProperty("ZoneDistMin");
	m_distMax = (float)GetFloatProperty("ZoneDistMax");
	m_heightMin = (float)GetFloatProperty("ZoneHeightMin");
	m_heightMax = (float)GetFloatProperty("ZoneHeightMax");
	m_pointStride = (int)GetIntegerProperty("PointStride");
	m_threshold = 5;
	m_firstFrame = true;

	// Hold-timer init
	m_holdActive = false;
	m_lastDetectionTime = 0;

	if (m_pointStride < 3)
	{
		ReportWarning("PointStride < 3 — forcing to 3.");
		m_pointStride = 3;
	}

	ReportInfo(MAPSStreamedString()
		<< "ObstacleDetection ready."
		<< "  PointStride=" << m_pointStride
		<< "  Reading cloud via raw Data() — no type check."
		<< "  3-second brake hold enabled.");
}

void MAPSObstacleDetection::Core()
{
	MAPSIOElt* eltCloud = StartReading(Input("pointcloud"));
	if (eltCloud == NULL)
		return;

	// --- Threshold update ---------------------------------------------------
	// SamplingReader: only present when the upstream has a new value.
	// Sliders emit a 4-byte float; reading 8 bytes and treating them as a
	// double produces garbage that can silently evaluate to ~0, causing false
	// zero-threshold breaks. Read exactly sizeof(float) bytes and validate
	// before touching m_threshold.
	MAPSIOElt* eltThresh = StartReading(Input("threshold"));
	if (eltThresh != NULL)
	{
		const void* tRaw = eltThresh->Data();
		int         tSize = eltThresh->VectorSize(); // in typed units

		if (tRaw != NULL && tSize >= 1)
		{
			float fVal = 0.0f;
			memcpy(&fVal, tRaw, sizeof(float));

			// Only accept a strictly positive, finite value to avoid
			// clobbering m_threshold with garbage or an unintended zero.
			if (fVal > 0.0f && fVal <= 100000.0f)
			{
				m_threshold = static_cast<int>(fVal);
				ReportInfo(MAPSStreamedString()
					<< "Threshold updated to " << m_threshold);
			}
			else
			{
				ReportWarning(MAPSStreamedString()
					<< "Ignoring suspicious threshold raw value: " << fVal);
			}
		}
		StopReading(Input("threshold"));
	}
	// ------------------------------------------------------------------------

	int pointCount = CountPointsInZone(eltCloud);

	// Grab timestamp before releasing the element
	MAPSTimestamp now = eltCloud->Timestamp();
	StopReading(Input("pointcloud"));

	// --- 3-second brake hold logic ------------------------------------------
	static const MAPSTimestamp kHoldDuration = 3000000LL; // 3 s in microseconds

	bool rawDetection = (pointCount > m_threshold);

	if (rawDetection)
	{
		// (Re)arm the hold window on every positive frame — this also
		// extends the hold if the obstacle is still present mid-window.
		m_lastDetectionTime = now;
		m_holdActive = true;
	}

	bool outputDetection = false;
	if (m_holdActive)
	{
		MAPSTimestamp elapsed = now - m_lastDetectionTime;
		if (elapsed < kHoldDuration)
		{
			outputDetection = true;   // still inside the 3-second window
		}
		else
		{
			m_holdActive = false;  // window expired — release the brake
			outputDetection = false;
		}
	}
	// ------------------------------------------------------------------------

	MAPSIOElt* eltOut = StartWriting(Output("detection"));
	eltOut->Integer32() = outputDetection ? 1 : 0;
	StopWriting(eltOut);

	ReportInfo(MAPSStreamedString()
		<< "Points: " << pointCount
		<< "  Thresh: " << m_threshold
		<< "  Raw: " << (rawDetection ? 1 : 0)
		<< "  Output: " << (outputDetection ? 1 : 0)
		<< "  Hold: " << (m_holdActive ? 1 : 0));
}

void MAPSObstacleDetection::Death()
{
	ReportInfo("ObstacleDetection stopped.");
}

int MAPSObstacleDetection::CountPointsInZone(MAPSIOElt* eltCloud)
{
	const void* rawBuf = eltCloud->Data();
	if (rawBuf == NULL)
		return 0;

	int          vSize = eltCloud->VectorSize();
	const float* pts = static_cast<const float*>(rawBuf);
	int          nbPoints = vSize / m_pointStride;

	if (m_firstFrame)
	{
		m_firstFrame = false;
		ReportInfo(MAPSStreamedString()
			<< "First frame diagnostics:"
			<< "  VectorSize=" << vSize
			<< "  InterpA(scalars/stride)=" << nbPoints
			<< "  InterpB(points)=" << vSize
			<< "  Stride=" << m_pointStride);
	}

	if (nbPoints <= 0)
		return 0;

	int count = 0;
	for (int i = 0; i < nbPoints; ++i)
	{
		const float* p = pts + (i * m_pointStride);
		float x, y, z;
		memcpy(&x, p + 0, sizeof(float));
		memcpy(&y, p + 1, sizeof(float));
		memcpy(&z, p + 2, sizeof(float));

		if (x < -m_halfWidth || x > m_halfWidth) continue;
		if (y <  m_distMin || y > m_distMax)   continue;
		if (z <  m_heightMin || z > m_heightMax)  continue;
		++count;
	}
	return count;
}