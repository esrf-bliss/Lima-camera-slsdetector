//###########################################################################
// This file is part of LImA, a Library for Image Acquisition
//
// Copyright (C) : 2009-2011
// European Synchrotron Radiation Facility
// BP 220, Grenoble 38043
// FRANCE
//
// This is free software; you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation; either version 3 of the License, or
// (at your option) any later version.
//
// This software is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program; if not, see <http://www.gnu.org/licenses/>.
//###########################################################################

namespace SlsDetector
{

%TypeHeaderCode
#include "SlsDetectorCamera.h"
%End

class Camera : public HwMaxImageSizeCallbackGen, public EventCallbackGen
{
public:
	Camera(std::string config_fname, int det_id = 0);
	virtual ~Camera();

	SlsDetector::Type getType();
	SlsDetector::Model *getModel();
	std::vector<std::string> getHostnameList();
	int getNbDetModules();

	void setModuleActive(int mod_idx, bool  active);
	void getModuleActive(int mod_idx, bool& active /Out/);

	SlsDetector::BufferMgr *getBuffer();

	void setPixelDepth(SlsDetector::PixelDepth  pixel_depth);
	void getPixelDepth(SlsDetector::PixelDepth& pixel_depth /Out/);

	void setRawMode(bool  raw_mode);
	void getRawMode(bool& raw_mode /Out/);

	SlsDetector::AcqState getAcqState();
	void waitAcqState(SlsDetector::AcqState state);
	SlsDetector::AcqState waitNotAcqState(SlsDetector::AcqState state);

	void getFrameDim(FrameDim& frame_dim /Out/, bool raw = false);

	void putCmd(const std::string& s, int idx = -1);
	std::string getCmd(const std::string& s, int idx = -1);

	int getFramesCaught();
	int getLastFrameCaught();
	SlsDetector::Defs::DetStatus getDetStatus();
	SlsDetector::Defs::DetStatus getDetTrigStatus();

	void setTrigMode(SlsDetector::Defs::TrigMode  trig_mode);
	void getTrigMode(SlsDetector::Defs::TrigMode& trig_mode /Out/);
	void setNbFrames(unsigned long  nb_frames);
	void getNbFrames(unsigned long& nb_frames /Out/);
	void setExpTime(double  exp_time);
	void getExpTime(double& exp_time /Out/);
	void setLatTime(double  lat_time);
	void getLatTime(double& lat_time /Out/);
	void setFramePeriod(double  frame_period);
	void getFramePeriod(double& frame_period /Out/);

	void getNbDetFrames(unsigned long& nb_det_frames /Out/);
	void getNbDetTriggers(unsigned long& nb_det_triggers /Out/);

	void setSkipFrameFreq(unsigned long  skip_frame_freq);
	void getSkipFrameFreq(unsigned long& skip_frame_freq /Out/);
	void setSkipFrameIdx(unsigned long  skip_frame_idx);
	void getSkipFrameIdx(unsigned long& skip_frame_idx /Out/);

	// setDAC: mod_idx: 0-N=module, -1=all
	void setDAC(int mod_idx, SlsDetector::Defs::DACIndex dac_idx,
		    int  val,       bool milli_volt = false);
	void getDAC(int mod_idx, SlsDetector::Defs::DACIndex dac_idx,
	     	    int& val /Out/, bool milli_volt = false);
	void getDACList(SlsDetector::Defs::DACIndex dac_idx,
			std::vector<int>& val_list /Out/,
			bool milli_volt = false);

	void getTemp(int mod_idx, SlsDetector::Defs::TempIndex temp_idx,
		     int& val /Out/);
	void getTempList(SlsDetector::Defs::TempIndex temp_idx,
		         std::vector<int>& val_list /Out/);

	void setHighVoltage(int  hvolt);
	void getHighVoltage(int& hvolt /Out/);

	void setSettings(SlsDetector::Defs::Settings  settings);
	void getSettings(SlsDetector::Defs::Settings& settings /Out/);

	void setTolerateLostPackets(bool  tol_lost_packets);
	void getTolerateLostPackets(bool& tol_lost_packets /Out/);

	void prepareAcq();
	void startAcq();
	void stopAcq();

	void onProcessingFinished();

	void triggerFrame();

	void getStats(SlsDetector::Stats& stats /Out/, int recv_idx=-1);

	void setPixelDepthCPUAffinityMap(
		SlsDetector::PixelDepthCPUAffinityMap aff_map);
	void getPixelDepthCPUAffinityMap(
		SlsDetector::PixelDepthCPUAffinityMap& aff_map /Out/);

	SlsDetector::GlobalCPUAffinityMgr::ProcessingFinishedEvent *
		getProcessingFinishedEvent();

private:
	Camera(const SlsDetector::Camera& o);
};


}; // namespace SlsDetector
