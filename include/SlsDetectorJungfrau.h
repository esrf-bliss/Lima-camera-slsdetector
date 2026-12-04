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

#ifndef __SLS_DETECTOR_JUNGFRAU_H
#define __SLS_DETECTOR_JUNGFRAU_H

#include "SlsDetectorCamera.h"
#include "SlsDetectorDoubleBuffer.h"

#include "processlib/SinkTask.h"

#include <array>
#include <variant>
#include <memory>

namespace lima 
{

namespace SlsDetector
{

typedef std::array<Data, 3> JungfrauGainDataSet;

// Used by GainPed ImgProc V2
typedef double V4DF __attribute__ ((vector_size (32)));

// pixel calibration: 3 + 1 gains & pedestals
// gain 2 is coded by detector as 3 -> G0, G1, 0, G2
struct PixelCalib4 {
	V4DF gain_1;     // gain^-1
	V4DF ped;
};

// Used by GainPed ImgProc V3
struct PixelCalib {
	float gain_1;     // gain^-1
	unsigned int ped;
};

class Jungfrau : public Model
{
	DEB_CLASS_NAMESPC(DebModCamera, "Jungfrau", "SlsDetector");

 public:
	typedef Defs::GainMode GainMode;

	static constexpr int NbStorageCells = 16;
	static constexpr int DefaultStorageCell = 15;

	class GainPed
	{
		DEB_CLASS_NAMESPC(DebModCamera, "Jungfrau::GainPed",
				  "SlsDetector");
	public:
		struct Calib {
			JungfrauGainDataSet gain_map;
			JungfrauGainDataSet ped_map;
			// used by V2
			Data gain_ped_map4;
			// used by V3
			PerNumaNode<JungfrauGainDataSet> gain_ped_map;

			void clear() {
				for (auto& d: gain_map) clearData(d);
				for (auto& d: ped_map) clearData(d);

				clearData(gain_ped_map4);

				gain_ped_map.forEachNode([](auto& ds) {
					for (auto& d: ds) clearData(d);
				    });
			}

			void update();
			void updateV2();
			void updateV3();
		};

		enum MapType { Map16, Map32 };

		static constexpr double DefaultCalibEnergy = 12.0; // keV

		struct Map16Data {
			static constexpr MapType Type = Map16;
			static constexpr double DefaultKevAdus =
				1.15552007e-02 / DefaultCalibEnergy;
			static constexpr double DefaultCoeffs[3][2] = {
				{ 8.654262e+1, -83556.9},
				{-3.309899e+0,  18267.3},
				{-2.350506e-1,  15250.7},
			};
			static constexpr Data::TYPE DataType = Data::INT16;
			using Pixel = short;
		};

		struct Map32Data {
			static constexpr MapType Type = Map32;
			static constexpr double DefaultKevAdus =
				5.49821338e+02 / DefaultCalibEnergy;
			static constexpr double DefaultCoeffs[3][2] = {
				{ 1.000048e+0,    -0.4}, // effectively {1, 0}
				{-3.824832e-2, 15071.6}, // G0 x26
				{-2.716186e-3, 15023.8}, // G1 x14
			};
			static constexpr Data::TYPE DataType = Data::INT32;
			using Pixel = int;
		};

		GainPed(Jungfrau *jungfrau);

		void setMapType(MapType  map_type);
		void getMapType(MapType& map_type);

		void updateImageSize(Size size, bool raw);

		void getDefaultCalib(Calib& calib);

		Data::TYPE getDataType();

		void processFrame(Data& data, Data& proc,
				  const FrameMetadata& md);

		void setCurrStorageCell(int  sc);
		void getCurrStorageCell(int& sc);

		void setCalib(const Calib& calib);
		void getCalib(Calib& calib);

		void setCalibKevAdus(double  kev_adus);
		void getCalibKevAdus(double& kev_adus);

		void setThresholdActive(bool thres_active);
		void getThresholdActive(bool& thres_active);

		void setThresholdAdus(double  thres_adus);
		void getThresholdAdus(double& thres_adus);

		void setProcVariant(int  proc_variant);
		void getProcVariant(int& proc_variant);

	private:
		template <class M> struct Impl {
			DEB_CLASS_NAMESPC(DebModCamera,
					  "Jungfrau::GainPed::Impl",
					  "SlsDetector");
		public:
			using Map = M;
			using CalibMap = std::map<int, Calib>;

			enum ProcVariant { V1 = 1, V2, V3 };

			Impl(Jungfrau *j) : m_jungfrau(j)
			{ setCurrStorageCell(DefaultStorageCell); }

			void setCurrStorageCell(int sc);
			int getCurrStorageCell() { return m_curr_sc; }

			void updateImageSize(Size size, bool raw);
			CalibMap::iterator checkCalib(int sc);
			void getDefaultCalib(Calib& calib);
			void setDefaultCalib();

			void processFrame(Data& data, Data& proc,
					  const FrameMetadata& md);
			void processFrameV1(Data& data, Data& proc,
					    const FrameMetadata& md);
			void processFrameV2(Data& data, Data& proc,
					    const FrameMetadata& md);
			void processFrameV3(Data& data, Data& proc,
					    const FrameMetadata& md);

			void setCalibKevAdus(double kev_adus)
			{ m_calib_kev_adus = kev_adus; }
			double getCalibKevAdus() const
			{ return m_calib_kev_adus; }

			Calib& getCalib(int sc)
			{ return m_calib_map.at(sc); }
			const Calib& getCalib(int sc) const
			{ return m_calib_map.at(sc); }

			Calib& currCalib()
			{ return getCalib(m_curr_sc); }
			const Calib& currCalib() const
			{ return getCalib(m_curr_sc); }

			void setThresholdActive(bool thres_active)
			{ m_thres_active = thres_active; }
			bool getThresholdActive() const
			{ return m_thres_active; }

			void setThresholdAdus(double thres_adus)
			{ m_thres_adus = thres_adus; }
			double getThresholdAdus() const
			{ return m_thres_adus; }

			void setProcVariant(int proc_variant)
			{
				DEB_MEMBER_FUNCT();
				switch (proc_variant) {
				case 1:
				case 2:
				case 3:
					m_proc_variant = ProcVariant(proc_variant);
					break;
				default:
					THROW_HW_ERROR(Error)
						<< "Invalid "
						<< DEB_VAR1(proc_variant);
				}
			}
			int getProcVariant() const
			{ return int(m_proc_variant); }

			Jungfrau *m_jungfrau;
			Size m_size;
			bool m_raw;
			int m_pixels{0};
			int m_curr_sc;
			CalibMap m_calib_map;
			double m_calib_kev_adus;
			bool m_thres_active{false};
			double m_thres_adus{0};
			ProcVariant m_proc_variant{V1};
		};
		using AnyImpl = std::variant<Impl<Map16Data>, Impl<Map32Data>>;

		Jungfrau *m_jungfrau;
		AnyImpl m_impl;
		Size m_size;
		bool m_raw;
	};

	class ImgProcTask : public SinkTaskBase
	{
		DEB_CLASS_NAMESPC(DebModCamera, "Jungfrau::ImgProcTask",
				  "SlsDetector");
	public:
		ImgProcTask(Jungfrau *jungfrau);

		virtual void process(Data& data);
	private:
		Jungfrau *m_jungfrau;
	};

	enum ImgSrc { Raw, GainPedCorr };

	Jungfrau(Camera *cam);
	~Jungfrau();

	virtual void getFrameDim(FrameDim& frame_dim, bool raw = false);
	virtual void getAcqFrameDim(FrameDim& frame_dim, bool raw = false);

	virtual void getDetMap(Data& det_map);

	virtual std::string getName();
	virtual void getPixelSize(double& x_size, double& y_size);

	virtual void getDACInfo(NameList& name_list, IntList& idx_list,
				IntList& milli_volt_list);
	virtual void getTempInfo(NameList& name_list, IntList& idx_list,
				 FloatList& factor_list, 
				 FloatList& min_val_list);

	virtual void getTimeRanges(TimeRanges& time_ranges);

	virtual bool checkTrigMode(TrigMode trig_mode);

	// Jungfrau sends one frame per active SC per trigger
	virtual FrameType getSdkNbFrames(FrameType nb_frames);

	// the returned object must be deleted by the caller
	ImgProcTask *createImgProcTask();

	void setHighVoltage(int  hvolt);
	void getHighVoltage(int& hvolt);

	void setGainMode(GainMode  gain_mode);
	void getGainMode(GainMode& gain_mode);

	void setImgProcConfig(std::string  config);
	void getImgProcConfig(std::string &config);

	void readGainADCMaps(Data& gain_map, Data& adc_map, FrameType& frame);

	void readGainPedProcMap(Data& proc_map, FrameType& frame);
	void readAveMap(Data& ave_map, FrameType& nb_frames, FrameType& frame);

	void setGainPedMapType(GainPed::MapType  map_type);
	void getGainPedMapType(GainPed::MapType& map_type);

	void setGainPedCalib(const GainPed::Calib& calib)
	{ m_gain_ped_img_proc->m_gain_ped.setCalib(calib); }
	void getGainPedCalib(GainPed::Calib& calib)
	{ m_gain_ped_img_proc->m_gain_ped.getCalib(calib); }

	void setCalibKevAdus(double  kev_adus)
	{ m_gain_ped_img_proc->m_gain_ped.setCalibKevAdus(kev_adus); }
	void getCalibKevAdus(double& kev_adus)
	{ m_gain_ped_img_proc->m_gain_ped.getCalibKevAdus(kev_adus); }

	void setGainPedCalibCurrStorageCell(int  sc)
	{ m_gain_ped_img_proc->m_gain_ped.setCurrStorageCell(sc); }
	void getGainPedCalibCurrStorageCell(int& sc)
	{ m_gain_ped_img_proc->m_gain_ped.getCurrStorageCell(sc); }

	void setGainPedProcVariant(int  proc_variant)
	{ m_gain_ped_img_proc->m_gain_ped.setProcVariant(proc_variant); }
	void getGainPedProcVariant(int &proc_variant)
	{ m_gain_ped_img_proc->m_gain_ped.getProcVariant(proc_variant); }

	void setAveCurrStorageCell(int  sc)
	{ m_ave_img_proc->setCurrStorageCell(sc); }
	void getAveCurrStorageCell(int& sc)
	{ m_ave_img_proc->getCurrStorageCell(sc); }

	void setStorageCellStart(int  sc);
	void getStorageCellStart(int& sc);

	void setNbAdditionalStorageCells(int  add_sc);
	void getNbAdditionalStorageCells(int& add_sc);

	void setStorageCellDelay(double  sc_delay);
	void getStorageCellDelay(double& sc_delay);

	void setFilterThresholdActive(bool  thres_active)
	{ m_gain_ped_img_proc->m_gain_ped.setThresholdActive(thres_active); }
	void getFilterThresholdActive(bool& thres_active)
	{ m_gain_ped_img_proc->m_gain_ped.getThresholdActive(thres_active); }
	void setFilterThresholdAdus(double  thres_adus)
	{ m_gain_ped_img_proc->m_gain_ped.setThresholdAdus(thres_adus); }
	void getFilterThresholdAdus(double& thres_adus)
	{ m_gain_ped_img_proc->m_gain_ped.getThresholdAdus(thres_adus); }

	void setDelayAfterTrigger(double  trig_delay);
	void getDelayAfterTrigger(double& trig_delay);

	void setImgSrc(ImgSrc  img_src);
	void getImgSrc(ImgSrc& img_src);

	virtual bool isXferActive();

	virtual Reconstruction *getReconstruction()
	{ return m_reconstruction; }

	static int getStorageCell(const slsDetectorDefs::sls_detector_header *h)
	{
		DEB_STATIC_FUNCT();
		if (h->detType != slsDetectorDefs::JUNGFRAU)
			THROW_HW_ERROR(Error) << "Detector is not a Jungfrau";
		auto& daq_info = h->detSpec3;
		return (daq_info >> 8) & 0xf;
	}

 protected:
	virtual void updateImageSize();

	virtual bool checkSettings(Settings settings);

	virtual void prepareAcq();
	virtual void startAcq();
	virtual void stopAcq();

	virtual void onProcessingFinished();

 private:
	friend class GainPed;

	typedef std::vector<Receiver *> RecvList;
	
	class ImgProcBase
	{
		DEB_CLASS_NAMESPC(DebModCamera, "Jungfrau::ImgProcBase", 
				  "SlsDetector");
	public:
		typedef std::vector<int> DataDims;

		ImgProcBase(Jungfrau *jungfrau, std::string name);
		virtual ~ImgProcBase();

		int getNbJungfrauModules()
		{ return m_nb_jungfrau_modules; }

		virtual void updateImageSize(Size size, bool raw);
		virtual void prepareAcq();
		virtual void clear();
		virtual bool consumesRawData() = 0;
		virtual void processFrame(Data& data,
					  const FrameMetadata& md) = 0;

	protected:
		friend class Jungfrau;
		Jungfrau *m_jungfrau;
		std::string m_name;
		int m_nb_jungfrau_modules;
		bool m_raw;
		int m_pixels;
		Size m_frame_size;
		Point m_det_mods;
	};

	typedef std::vector<ImgProcBase *> ImgProcList;

	template <class T>
	class ReadHelper {
		DEB_CLASS_NAMESPC(DebModCamera, "Jungfrau::ReadHelper", 
				  "SlsDetector");
	public:
		typedef DoubleBuffer<T> DBuffer;
		typedef DoubleBufferReader<T> Reader;
		typedef std::shared_ptr<Reader> ReaderPtr;

		ReaderPtr createReader(DBuffer& b, FrameType& frame) {
			DEB_MEMBER_FUNCT();
			ReaderPtr r = std::make_shared<Reader>(b, frame);
			frame = r->getCounter();
			return r;
		}

		void addReaderData(ReaderPtr reader, Data& src, Data& ref) {
			DEB_MEMBER_FUNCT();
			ReaderBuffer *buffer = new ReaderBuffer(reader);
			makeDataRef(buffer, src, ref);
		}

	protected:
		class ReaderBuffer : public BufferBase {
			DEB_CLASS_NAMESPC(DebModCamera,
					  "Jungfrau::ReadHelper::ReaderBuffer", 
					  "SlsDetector");
		public:
			ReaderBuffer(ReaderPtr reader) : m_reader(reader)
			{ DEB_CONSTRUCTOR(); }

			virtual ~ReaderBuffer()
			{ DEB_DESTRUCTOR(); }

			const char *type() const override
			{ return "JungfrauReader"; }

		private:
			ReaderPtr m_reader;
		};
	};

	class GainADCMapImgProc : public ImgProcBase
	{
		DEB_CLASS_NAMESPC(DebModCamera, "Jungfrau::GainADCMapImgProc", 
				  "SlsDetector");
	public:
		GainADCMapImgProc(Jungfrau *jungfrau);

		virtual void updateImageSize(Size size, bool raw);
		virtual void clear();
		virtual bool consumesRawData() { return true; }
		virtual void processFrame(Data& data, const FrameMetadata& md);

		void readGainADCMaps(Data& gain_map, Data& adc_map,
				     FrameType& frame);

	private:
		struct MapData {
			Data gain_map;
			Data adc_map;

			MapData() {
				gain_map.type = Data::UINT8;
				adc_map.type = Data::UINT16;
			}
			void updateSize(Size size) {
				updateDataSize(gain_map, size);
				updateDataSize(adc_map, size);
			};
			void clear() {
				clearData(gain_map);
				clearData(adc_map);
			}
		};

		typedef ReadHelper<MapData> Helper;
		typedef typename Helper::DBuffer DBuffer;

		DBuffer m_buffer;
		AutoPtr<Helper> m_helper;
	};

	class GainPedImgProc : public ImgProcBase
	{
		DEB_CLASS_NAMESPC(DebModCamera, "Jungfrau::GainPedImgProc", 
				  "SlsDetector");
	public:
		GainPedImgProc(Jungfrau *jungfrau);

		virtual void updateImageSize(Size size, bool raw);
		virtual void clear();
		virtual bool consumesRawData() { return true; }
		virtual void processFrame(Data& data, const FrameMetadata& md);

		void readProcMap(Data& proc_map, FrameType& frame);

		GainPed m_gain_ped;

	private:
		struct MapData {
			Data proc_map;

			MapData() { proc_map.type = Data::INT32; }

			void updateSize(Size size) {
				updateDataSize(proc_map, size);
			};
			void clear() { clearData(proc_map); }
		};

		typedef ReadHelper<MapData> Helper;
		typedef typename Helper::DBuffer DBuffer;

		DBuffer m_buffer;
		AutoPtr<Helper> m_helper;
	};

	class AveImgProc : public ImgProcBase
	{
		DEB_CLASS_NAMESPC(DebModCamera, "Jungfrau::AveImgProc", 
				  "SlsDetector");
	public:
		AveImgProc(Jungfrau *jungfrau);

		virtual void updateImageSize(Size size, bool raw);
		virtual void clear();
		virtual bool consumesRawData() { return true; }
		virtual void processFrame(Data& data, const FrameMetadata& md);

		void setCurrStorageCell(int  sc);
		void getCurrStorageCell(int& sc) { sc = m_curr_sc; }

		void readAveMap(Data& ave_map, FrameType& nb_frames,
				FrameType& frame);

	private:
		template <class M>
		void processFrameFunct(Data& data, const FrameMetadata& md);

		struct MapData {
			Data ave_map;
			FrameType nb_frames;

			MapData() { ave_map.type = Data::DOUBLE; }

			void updateSize(Size size) {
				updateDataSize(ave_map, size);
			};
			void clear() { clearData(ave_map); }
		};

		typedef ReadHelper<MapData> Helper;
		typedef typename Helper::DBuffer DBuffer;

		struct SCData {
			DBuffer buffer;
			AutoPtr<Helper> helper;
			Data acc;
			int nb_frames;
			SCData();
		};

		int m_curr_sc;
		std::array<SCData, NbStorageCells> m_sc_data;
	};

	class ModelReconstruction : public SlsDetector::Reconstruction
	{
		DEB_CLASS_NAMESPC(DebModCamera, "Jungfrau::ModelReconstruction", 
				  "SlsDetector");
	public:
		ModelReconstruction(Jungfrau *jungfrau)
			: SlsDetector::Reconstruction(jungfrau->getCamera()),
			  m_jungfrau(jungfrau)
		{}

		virtual Data processModel(Data& data, const FrameMetadata& md);

	private:
		friend class Jungfrau;
		Jungfrau *m_jungfrau;
	};

	bool getRawMode() {
		bool raw;
		getCamera()->getRawMode(raw);
		return raw;
	}

	static void updateDataSize(Data& d, Size size) {
		std::vector<int> data_dims{size.getWidth(), size.getHeight()};
		if (d.empty() || (d.dimensions != data_dims)) {
			d.dimensions = data_dims;
			BufferBase *b = new DataBuffer(d.size());
			d.setBuffer(b);
			b->unref();
			clearData(d);
		}
	}

	static void clearData(Data& d) {
		void *p = d.data();
		if (p)
			memset(p, 0, d.size());
	}

	static void makeDataRef(BufferBase *b, Data& src, Data& ref) {
		ref.type = src.type;
		ref.dimensions = src.dimensions;
		ref.frameNumber = src.frameNumber;
		ref.timestamp = src.timestamp;
		ref.header = src.header;
		b->data = src.data();
		ref.setBuffer(b);
		b->unref();
	}

	class DataBuffer : public BufferBase {
	public:
		DataBuffer(int size)
			: m_mem_buffer(new MemBuffer(size))
		{ data = m_mem_buffer->getPtr(); }
		DataBuffer(int size, Allocator::Ref alloc)
			: m_mem_buffer(new MemBuffer(size, alloc))
		{ data = m_mem_buffer->getPtr(); }
		virtual const char *type() const
		{ return "JungfrauDataBuffer"; }
	private:
		AutoPtr<MemBuffer> m_mem_buffer;
	};

	static void initData(Data& d, Size size, Data::TYPE type) {
		std::vector<int> dims = {size.getWidth(), size.getHeight()};
		if ((d.type != type) || (d.dimensions != dims)) {
			d.type = type;
			d.dimensions = dims;
			BufferBase *b = new DataBuffer(d.size());
			d.setBuffer(b);
			b->unref();
			clearData(d);
		}
	}

	void addImgProc(ImgProcBase *img_proc);
	void removeImgProc(ImgProcBase *img_proc);
	void removeAllImgProc();
	void doSetImgProcConfig(std::string config, bool force);

	Data getRawData(Data& data)
	{ return m_reconstruction->getRawData(data); }

	int getNbJungfrauModules()
	{ return getNbDetModules(); }

	int getNbRecvs()
	{ return getCamera()->getNbRecvs(); }

	int m_nb_sc;
	int m_sc_start;
	AutoPtr<GainPedImgProc> m_gain_ped_img_proc;
	AutoPtr<GainADCMapImgProc> m_gain_adc_map_img_proc;
	AutoPtr<AveImgProc> m_ave_img_proc;
	std::string m_img_proc_config;
	ImgProcList m_img_proc_list;
	ImgSrc m_img_src;
	ModelReconstruction *m_reconstruction;
	SimpleStat m_gain_ped_proc_time_stat;
};

std::ostream& operator <<(std::ostream& os,
			  Jungfrau::GainPed::MapType map_type);
std::istream& operator >>(std::istream& is,
			  Jungfrau::GainPed::MapType& map_type);
std::ostream& operator <<(std::ostream& os, Jungfrau::ImgSrc src);
std::istream& operator >>(std::istream& is, Jungfrau::ImgSrc& src);

} // namespace SlsDetector

} // namespace lima



#endif // __SLS_DETECTOR_JUNGFRAU_H
