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

#ifndef __SLS_DETECTOR_CAMERA_H
#define __SLS_DETECTOR_CAMERA_H

#include "SlsDetectorReceiver.h"
#include "SlsDetectorCPUAffinity.h"
#include "SlsDetectorModel.h"

#include "sls/Detector.h"

#include "lima/HwMaxImageSizeCallback.h"
#include "lima/Event.h"

#include <queue>

namespace lima 
{

namespace SlsDetector
{

class Eiger;

class Camera : public HwMaxImageSizeCallbackGen, public EventCallbackGen
{
	DEB_CLASS_NAMESPC(DebModCamera, "Camera", "SlsDetector");

public:
	typedef Defs::TrigMode TrigMode;
	typedef Defs::Settings Settings;
	typedef Defs::DACIndex DACIndex;
	typedef Defs::TempIndex TempIndex;
	typedef Defs::DetStatus DetStatus;

	Camera(std::string config_fname, int det_id = 0);
	Camera(const Camera& o) = delete;
	virtual ~Camera();

	Type getType();

	Model *getModel()
	{ return m_model; }

	NameList getHostnameList()
	{ return m_input_data->host_name_list; }

	int getNbDetModules()
	{ return m_input_data->host_name_list.size(); }

	int getNbRecvs()
	{ return m_recv_list.size(); }

	Receiver* getRecv(int i)
	{ return m_recv_list[i]; }

	BufferMgr *getBuffer()
	{ return &m_buffer; }

	void setModuleActive(int mod_idx, bool  active);
	void getModuleActive(int mod_idx, bool& active);

	void setPixelDepth(PixelDepth  pixel_depth);
	void getPixelDepth(PixelDepth& pixel_depth);

	void setRawMode(bool  raw_mode);
	void getRawMode(bool& raw_mode);

	AcqState getAcqState();
	void waitAcqState(AcqState state);
	AcqState waitNotAcqState(AcqState state);

	void getFrameDim(FrameDim& frame_dim, bool raw = false)
	{ m_model->getFrameDim(frame_dim, raw); }

	void putCmd(const std::string& s, int idx = -1);
	std::string getCmd(const std::string& s, int idx = -1);

	int getFramesCaught();
	int getLastFrameCaught();
	DetStatus getDetStatus();
	DetStatus getDetTrigStatus();

	void setTrigMode(TrigMode  trig_mode);
	void getTrigMode(TrigMode& trig_mode);
	void setNbFrames(FrameType  nb_frames);
	void getNbFrames(FrameType& nb_frames);
	void setExpTime(double  exp_time);
	void getExpTime(double& exp_time);
	void setLatTime(double  lat_time);
	void getLatTime(double& lat_time);
	void setFramePeriod(double  frame_period);
	void getFramePeriod(double& frame_period);

	void getNbDetFrames(FrameType& nb_det_frames);
	void getNbDetTriggers(FrameType& nb_det_triggers);

	void setSkipFrameFreq(FrameType  skip_frame_freq);
	void getSkipFrameFreq(FrameType& skip_frame_freq);
	void setSkipFrameIdx(FrameType  skip_frame_idx);
	void getSkipFrameIdx(FrameType& skip_frame_idx);

	// setDAC: mod_idx: 0-N=module, -1=all
	void setDAC(int mod_idx, DACIndex dac_idx, int  val, 
		    bool milli_volt = false);
	void getDAC(int mod_idx, DACIndex dac_idx, int& val, 
		    bool milli_volt = false);
	void getDACList(DACIndex dac_idx, IntList& val_list,
			bool milli_volt = false);

	void getTemp(int mod_idx, TempIndex temp_idx, int& val);
	void getTempList(TempIndex temp_idx, IntList& val_list);

	void setHighVoltage(int  hvolt);
	void getHighVoltage(int& hvolt);

	void setSettings(Settings  settings);
	void getSettings(Settings& settings);

	void setTolerateLostPackets(bool  tol_lost_packets);
	void getTolerateLostPackets(bool& tol_lost_packets);

	void prepareAcq();
	void startAcq();
	void stopAcq();

	void onProcessingFinished()
	{ m_model->onProcessingFinished(); }

	void triggerFrame();

	void registerTimeRangesChangedCallback(TimeRangesChangedCallback& cb);
	void unregisterTimeRangesChangedCallback(TimeRangesChangedCallback& cb);

	void getStats(Stats& stats, int recv_idx=-1);

	void setPixelDepthCPUAffinityMap(PixelDepthCPUAffinityMap aff_map);
	void getPixelDepthCPUAffinityMap(PixelDepthCPUAffinityMap& aff_map);

	GlobalCPUAffinityMgr::ProcessingFinishedEvent *
		getProcessingFinishedEvent();

	void reportException(Exception& e, std::string name);

	static sls::ns NSec(double x)
	{
		std::chrono::duration<double> sec(x);
		return std::chrono::duration_cast<sls::ns>(sec);
	}

	static double Sec(sls::ns ns)
	{
		std::chrono::duration<double> sec(ns);
		return sec.count();
	}

	static const std::string packet_sideband_data_key;

private:
	typedef std::map<int, int> RecvPortMap;
	typedef std::queue<int> FrameQueue;
	typedef std::vector<AutoPtr<Receiver> > RecvList;

	struct AppInputData
	{
		DEB_CLASS_NAMESPC(DebModCamera, "Camera::AppInputData", 
				  "SlsDetector");
	public:
		std::string config_file_name;
		NameList host_name_list;
		RecvPortMap recv_port_map;
		AppInputData(std::string cfg_fname);
		void parseConfigFile();
	};

	class AcqThread : public Thread
	{
		DEB_CLASS_NAMESPC(DebModCamera, "Camera::AcqThread", 
				  "SlsDetector");
	public:
		AcqThread(Camera *cam);

		virtual void start(AutoMutex& l);
		void stop(AutoMutex& l, bool wait);

	protected:
		virtual void threadFunction();

	private:
		typedef std::pair<bool, bool> Status;

		enum StopState {
			NoStop, StopRunning, StopFinished
		};

		class ExceptionCleanUp : Thread::ExceptionCleanUp
		{
			DEB_CLASS_NAMESPC(DebModCamera, 
					  "Camera::AcqThread::ExceptionCleanUp",
					  "SlsDetector");
		public:
			ExceptionCleanUp(AcqThread& thread, AutoMutex& l);
			virtual ~ExceptionCleanUp();
			void threadFinished();
		private:
			AutoMutex& m_lock;
			bool m_finished;
		};

		struct Stats {
			SimpleStat read_packets{1e6};
			SimpleStat wait_frame{1e6};
			SimpleStat new_frame{1e6};
			SimpleStat check_recv{1e6};
		};

		DetFrameImagePackets readRecvPackets(FrameType frame);
		Status newFrameReady(DetFrameImagePackets&& packets);
		void startAcq();
		void stopAcq();
		void onError(AutoMutex& l);

		Camera *m_cam;
		Cond& m_cond;
		AcqState& m_state;
		StopState m_stop_state;
		Stats m_stats;
	};

	friend class BufferMgr;
	friend class Model;
	friend class Receiver;
	friend class GlobalCPUAffinityMgr;
	friend class Reconstruction;

	friend class Eiger;

	void setModel(Model *model);

	AutoMutex lock()
	{ return AutoMutex(m_cond.mutex()); }

	void updateImageSize();
	void updateTimeRanges();
	void updateCPUAffinity(bool recv_restarted);
	void setRecvCPUAffinity(const RecvCPUAffinityList& recv_affinity_list);

	AcqState getEffectiveState(AutoMutex& l);

	void checkDetIdleStatus();
	void createReceivers();

	bool checkLostPackets();

	void waitLastSkippedFrame();
	void processLastSkippedFrame(int recv_idx);

	std::string execCmd(const std::string& s, bool put, int idx = -1);

	template <class T>
	void putNbCmd(const std::string& cmd, T val, int idx = -1)
	{
		std::ostringstream os;
		os << cmd << " " << val;
		putCmd(os.str(), idx);
	}

	template <class T>
	T getNbCmd(const std::string& cmd, int idx = -1)
	{
		std::string ans = getCmd(cmd, idx);
		std::istringstream is(ans);
		T val;
		is >> val;
		return val;
	}

	void setReceiverFifoDepth(int  fifo_depth);
	void getReceiverFifoDepth(int& fifo_depth);
	void resetFramesCaught();

	int m_det_id;
	Model *m_model;
	Cond m_cond;
	AutoPtr<AppInputData> m_input_data;
	AutoPtr<sls::Detector> m_det;
	RecvList m_recv_list;
	TrigMode m_trig_mode;
	FrameType m_lima_nb_frames;
	FrameType m_det_nb_frames;
	FrameType m_skip_frame_freq;
	FrameType m_skip_frame_idx;
	SortedIntList m_missing_last_skipped_frame;
	double m_last_skipped_frame_timeout;
	double m_exp_time;
	double m_lat_time;
	double m_frame_period;
	Settings m_settings;
	BufferMgr m_buffer;
	PixelDepth m_pixel_depth;
	bool m_raw_mode;
	AcqState m_state;
	Timestamp m_next_ready_ts;
	double m_new_frame_timeout;
	double m_abort_sleep_time;
	bool m_tol_lost_packets;
	FrameArray m_prev_ifa;
	TimeRangesChangedCallback *m_time_ranges_cb;
	PixelDepthCPUAffinityMap m_cpu_affinity_map;
	GlobalCPUAffinityMgr m_global_cpu_affinity_mgr;
	CPUAffinity m_acq_thread_cpu_affinity;
	AutoPtr<AcqThread> m_acq_thread;
};

} // namespace SlsDetector

} // namespace lima


#endif // __SLS_DETECTOR_CAMERA_H
