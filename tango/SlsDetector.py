############################################################################
# This file is part of LImA, a Library for Image Acquisition
#
# Copyright (C) : 2009-2026
# European Synchrotron Radiation Facility
# BP 220, Grenoble 38043
# FRANCE
#
# This is free software; you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation; either version 3 of the License, or
# (at your option) any later version.
#
# This software is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program; if not, see <http://www.gnu.org/licenses/>.
############################################################################
#=============================================================================
#
# file :        SlsDetector.py
#
# description : Python common source for the PSI/SlsDetector and its commands.
#                The class is derived from Device. It represents the
#                CORBA servant object which will be accessed from the
#                network. All commands which can be executed on the
#                SlsDetector are implemented in this file.
#
# project :     TANGO Device Server
#
# copyleft :    European Synchrotron Radiation Facility
#               BP 220, Grenoble 38043
#               FRANCE
#
#=============================================================================
#         (c) - Bliss - ESRF
#=============================================================================
#
import sys
import time, string
import numpy as np
import PyTango
from collections import OrderedDict
from functools import partial, reduce
from itertools import chain
from multiprocessing import Process
import re

from lima import core
from lima import slsdetector as SlsDetectorHw
from lima.server.AttrHelper import get_attr_4u, get_attr_string_value_list

def NumAffinity(a):
    return int(a.getMask()) if type(a) is SlsDetectorHw.CPUAffinity else a

def ConstListAttr(nl, vl=None, namespc=SlsDetectorHw.Defs):
    def g(x):
        n = ''
        was_cap = True
        for c in x:
            cap = c.isupper()
            sep = '_' if cap and not was_cap else ''
            n += sep + c.upper()
            was_cap = cap or not c.isalpha()
        return n

    if vl is None:
        vl = [getattr(namespc, n) for n in nl]
    return OrderedDict([(g(n), v) for n, v in zip(nl, vl)])


def to_bool(x, default_val=False):
    if x is None:
        return default_val
    elif type(x) is str:
        x = x.lower()
        if x == 'true':
            return True
        elif x == 'false':
            return False
        else:
            return bool(int(x))
    else:
        return bool(x)

#------------------------------------------------------------------
#    SlsDetector base device class
#------------------------------------------------------------------

class SlsDetector(PyTango.LatestDeviceImpl):

    core.DEB_CLASS(core.DebModule.DebModApplication, 'LimaSlsDetector')

    AttrNameRe = re.compile('_(?P<klass>[^_]+)__(?P<member>.+)')

#------------------------------------------------------------------
#    Device constructor
#------------------------------------------------------------------

    MilliVoltSuffix = '_mv'

    def __init__(self,*args) :
        PyTango.LatestDeviceImpl.__init__(self,*args)
        self.init_device()

#------------------------------------------------------------------
#    Device destructor
#------------------------------------------------------------------
    def delete_device(self):
        pass

#------------------------------------------------------------------
#    Device initialization
#------------------------------------------------------------------
    @core.DEB_MEMBER_FUNCT
    def init_device(self):
        self.set_state(PyTango.DevState.ON)
        self.get_device_properties(self.get_device_class())

        self.cam = _SlsDetectorCam
        self.model = self.cam.getModel()
        self.buffer = self.cam.getBuffer()

        self.__Prefix2Group = {'stats' : SlsDetectorHw.SimpleStat,
                               'buffer' : self.buffer}
        groups = '|'.join(self.__Prefix2Group.keys())
        self.attr_group_re = re.compile('(?P<action>(read|write))_' +
                                        '(?P<group>(%s))_' % groups +
                                        '(?P<attr>.+)')

        self.init_list_attr()
        self.init_dac_temp_attr()

        if self.initial_acq_params:
            self.perform_initial_acq(self.initial_acq_params)

        self.proc_finished = self.cam.getProcessingFinishedEvent()
        self.proc_finished.registerStatusCallback(_SlsDetectorControl)

        self.cam.setTolerateLostPackets(self.tolerate_lost_packets)
        aff_arr = self.pixel_depth_cpu_affinity_map
        if aff_arr:
            aff_str = ' '.join(aff_arr)
            try:
                aff_map = self.getPixelDepthCPUAffinityMapFromString(aff_str)
            except Exception as e:
                deb.Error("Invalid pixel_depth_cpu_affinity_map '%s': %s" %
                          (aff_str, e))
                raise
            self.printPixelDepthCPUAffinityMap(aff_map)
            self.cam.setPixelDepthCPUAffinityMap(aff_map)

        if self.buffer_max_memory:
            deb.Always("Setting buffer_max_memory: %s" % self.buffer_max_memory)
            self.buffer.setMaxMemory(int(self.buffer_max_memory))
        buffer_resize_policy = self.buffer_resize_policy
        packet_fifo_depth = self.buffer_packet_fifo_depth
        if packet_fifo_depth:
            if buffer_resize_policy and buffer_resize_policy.title() != "Manual":
                    raise ValueError("buffer_packet_fifo_depth requires "
                                     "Manual ResizePolicy")
            deb.Always("Setting Manual buffer_resize_policy")
            self.buffer.setResizePolicy(self.buffer.ResizePolicy.Manual)
            deb.Always("Setting buffer_packet_fifo_depth: %s" %
                       packet_fifo_depth)
            self.buffer.setPacketFifoDepth(int(packet_fifo_depth))
        elif buffer_resize_policy:
            deb.Always("Setting %s buffer_resize_policy" %
                       buffer_resize_policy.title())
            pol = self.__ResizePolicy[buffer_resize_policy.upper()]
            self.buffer.setResizePolicy(pol)

    def init_list_attr(self):
        nl = ['GenericDet', 'EigerDet', 'JungfrauDet']
        self.__Type = ConstListAttr(nl, namespc=SlsDetectorHw.Type)

        nl = ['PixelDepth4', 'PixelDepth8', 'PixelDepth16', 'PixelDepth32']
        bdl = map(lambda x: getattr(SlsDetectorHw.PixelDepth, x), nl)
        self.__PixelDepth = OrderedDict([(str(bd.value), bd) for bd in bdl])

        nl = ['Auto', 'Manual', 'Max']
        BufferMgr = SlsDetectorHw.BufferMgr
        self.__ResizePolicy = ConstListAttr(nl, namespc=BufferMgr.ResizePolicy)

    @core.DEB_MEMBER_FUNCT
    def init_dac_temp_attr(self):
        nb_modules = self.cam.getNbDetModules()
        name_list, idx_list, milli_volt_list = self.model.getDACInfo()
        attr_name_list = map(lambda n: 'dac_' + n, name_list)
        data_list = zip(idx_list, milli_volt_list)
        self.dac_attr_idx_list = list(zip(attr_name_list, data_list))
        for name, data in self.dac_attr_idx_list:
            attr_data_dict = {
                'name': name, 
                'dtype': PyTango.DevLong,
                'dformat': PyTango.SPECTRUM,
                'max_dim_x': nb_modules,
                'fget': self.read_dac,
                'fset': self.write_dac,
            }
            attr_data = PyTango.AttrData.from_dict(attr_data_dict)
            self.add_attribute(attr_data)

            idx, has_mv = data
            if has_mv:
                attr_data_dict['name'] = name + self.MilliVoltSuffix
                attr_data = PyTango.AttrData.from_dict(attr_data_dict)
                self.add_attribute(attr_data)

        name_list, idx_list, factor_list, min_val_list = self.model.getTempInfo()
        attr_name_list = ['temp_' + n.replace('Temp', '').lower()
                          for n in name_list]
        data_list = zip(idx_list, factor_list, min_val_list)
        self.temp_attr_idx_list = list(zip(attr_name_list, data_list))
        for name, data in self.temp_attr_idx_list:
            attr_data_dict = {
                'name': name, 
                'dtype': PyTango.DevDouble,
                'dformat': PyTango.SPECTRUM,
                'max_dim_x': nb_modules,
                'fget': self.read_temp,
            }
            attr_data = PyTango.AttrData.from_dict(attr_data_dict)
            self.add_attribute(attr_data)

    @core.DEB_MEMBER_FUNCT
    def perform_initial_acq(self, params):
        deb.Always("Performing initial setup acquisition: %s ..." % params)
        ct = _SlsDetectorControl
        acq = ct.acquisition()
        for x in params.split(','):
            n, v = x.split('=')
            attr_name = 'set' + ''.join([i.title() for i in n.split('_')])
            eval('acq.%s(%s)' % (attr_name, v))
        ct.prepareAcq()
        ct.startAcq()
        while ct.getStatus().AcquisitionStatus != core.AcqStatus.AcqReady:
            time.sleep(0.1)
        deb.Always("Done!")

    @core.DEB_MEMBER_FUNCT
    def getAttrStringValueList(self, attr_name):
        return get_attr_string_value_list(self, attr_name)

    @core.DEB_MEMBER_FUNCT
    def getDevAttr(self, name, obj=None):
        m = self.attr_group_re.match(name)
        if m:
            name = '%s_%s' % (m.group('action'), m.group('attr'))
            obj = self.__Prefix2Group[m.group('group')]
        m = self.AttrNameRe.match(name)
        if m and (m.group('klass') != 'SlsDetector'):
            member = m.group('member')
            if member in ['Type', 'PixelDepth', 'ResizePolicy']:
                return getattr(self, '_SlsDetector__' + member)
        obj = obj or self.cam
        return get_attr_4u(self, name, obj)

    @core.DEB_MEMBER_FUNCT
    def read_config_fname(self, attr):
        deb.Return("config_fname=%s" % self.config_fname)
        attr.set_value(self.config_fname)

    @core.DEB_MEMBER_FUNCT
    def putCmd(self, cmd):
        deb.Param("cmd=%s" % cmd)
        self.cam.putCmd(cmd);

    @core.DEB_MEMBER_FUNCT
    def getCmd(self, cmd):
        deb.Param("cmd=%s" % cmd)
        resp = self.cam.getCmd(cmd);
        deb.Return("resp=%s" % resp)
        return resp

    @core.DEB_MEMBER_FUNCT
    def read_dac_name_list(self, attr):
        dac_name_list = [n for n, (i, m) in self.dac_attr_idx_list]
        deb.Return("dac_name_list=%s" % (dac_name_list,))
        attr.set_value(dac_name_list)

    @core.DEB_MEMBER_FUNCT
    def read_dac_name_list_mv(self, attr):
        mv = self.MilliVoltSuffix
        dac_name_list = [n + mv for n, (i, m) in self.dac_attr_idx_list if m]
        deb.Return("dac_name_list=%s" % (dac_name_list,))
        attr.set_value(dac_name_list)

    @core.DEB_MEMBER_FUNCT
    def get_dac_name_mv(self, dac_name):
        mv = self.MilliVoltSuffix
        is_mv = dac_name.endswith(mv)
        if is_mv:
            dac_name = dac_name[:-len(mv)]
        return dac_name, is_mv

    @core.DEB_MEMBER_FUNCT
    def read_dac(self, attr):
        dac_name, milli_volt = self.get_dac_name_mv(attr.get_name())
        deb.Param("dac_name=%s, milli_volt=%s" % (dac_name, milli_volt))
        idx, has_mv = dict(self.dac_attr_idx_list)[dac_name]
        dac_idx = SlsDetectorHw.Defs.DACIndex(idx)
        val_list = self.cam.getDACList(dac_idx, milli_volt)
        deb.Return("val_list=%s" % val_list)
        attr.set_value(val_list)

    @core.DEB_MEMBER_FUNCT
    def write_dac(self, attr):
        dac_name, milli_volt = self.get_dac_name_mv(attr.get_name())
        idx, has_mv = dict(self.dac_attr_idx_list)[dac_name]
        deb.Param("dac_name=%s, milli_volt=%s" % (dac_name, milli_volt))
        dac_idx = SlsDetectorHw.Defs.DACIndex(idx)
        for i, val in self.get_write_mod_idx_val_list(attr):
            self.cam.setDAC(i, dac_idx, val, milli_volt)

    @core.DEB_MEMBER_FUNCT
    def get_write_mod_idx_val_list(self, attr):
        attr_name = attr.get_name()
        val_list = attr.get_write_value()
        deb.Param("attr_name=%s, val_list=%s" % (attr_name, val_list))
        msg = None
        nb_val = len(val_list)
        if (val_list < 0).sum() == nb_val:
            msg = 'Invalid %s: %s' % (attr_name, val_list)
        elif nb_val == 1:
            mod_idx_list = [-1]
        elif nb_val == self.cam.getNbDetModules():
            mod_idx_list = range(nb_val)
        else:
            msg = 'Invalid %s length: %s' % (att_name, val_list)
        if msg:
            deb.Error(msg)
            raise ValueError(msg)
        return [(i, val) for i, val in zip(mod_idx_list, val_list) if val >= 0]

    @core.DEB_MEMBER_FUNCT
    def read_temp_name_list(self, attr):
        temp_name_list = list(zip(*self.temp_attr_idx_list))[0]
        deb.Return("temp_name_list=%s" % (temp_name_list,))
        attr.set_value(temp_name_list)

    @core.DEB_MEMBER_FUNCT
    def read_temp(self, attr):
        idx, factor, min_val = dict(self.temp_attr_idx_list)[attr.get_name()]
        temp_idx = SlsDetectorHw.Defs.TempIndex(idx)
        val_list = self.cam.getTempList(temp_idx)
        out_arr = np.array(val_list, 'float64') * factor + min_val
        deb.Return("out_arr=%s" % out_arr)
        attr.set_value(out_arr)

    @core.DEB_MEMBER_FUNCT
    def read_max_frame_rate(self, attr):
        time_ranges = self.model.getTimeRanges()
        max_frame_rate = 1 / time_ranges.min_frame_period / 1e3;
        deb.Return("max_frame_rate=%s" % max_frame_rate)
        attr.set_value(max_frame_rate)

    @core.DEB_MEMBER_FUNCT
    def getStats(self, recv_idx_stats_name):
        recv_idx_str, stats_name = recv_idx_stats_name.split(':')
        recv_idx = int(recv_idx_str)
        deb.Param("recv_idx=%s, stats_name=%s");
        stats = self.cam.getStats(recv_idx)
        stat = getattr(stats, stats_name)
        stat_data = [stat.min(), stat.max(), stat.ave(), stat.std(), stat.n()]
        deb.Return("stat_data=%s" % stat_data)
        return stat_data

    @core.DEB_MEMBER_FUNCT
    def getStatsHistogram(self, recv_idx_stats_name):
        recv_idx_str, stats_name = recv_idx_stats_name.split(':')
        recv_idx = int(recv_idx_str)
        deb.Param("recv_idx=%s, stats_name=%s");
        stats = self.cam.getStats(recv_idx)
        stat = getattr(stats, stats_name)
        stat_data = np.array(stat.hist).flatten()
        deb.Return("stat_data=%s" % stat_data)
        return stat_data

    @core.DEB_MEMBER_FUNCT
    def getPixelDepthCPUAffinityMapFromString(self, aff_str):
        deb.Trace("aff_str=\"%s\"" % aff_str)
        CPUAffinity = SlsDetectorHw.CPUAffinity
        RecvCPUAffinity = SlsDetectorHw.RecvCPUAffinity
        NetDevRxQueueCPUAffinity = SlsDetectorHw.NetDevRxQueueCPUAffinity
        NetDevGroupCPUAffinity = SlsDetectorHw.NetDevGroupCPUAffinity
        GlobalCPUAffinity = SlsDetectorHw.GlobalCPUAffinity
        CPUMask = CPUAffinity
        def CPU(*x):
            if type(x[0]) in [tuple, list]:
                x = list(chain(*x))
            m = reduce(lambda a, b: a | b, map(lambda a: 1 << a, x))
            return CPUMask(m)
        NodeMask = lambda x: x
        def Node(*x):
            if type(x[0]) in [tuple, list]:
                x = list(chain(*x))
            m = reduce(lambda a, b: a | b, map(lambda a: 1 << a, x))
            return NodeMask(m)
        aff_map_raw = eval(aff_str)
        self.expandPixelDepthRefs(aff_map_raw)
        aff_map = {}
        for pixel_depth, aff_data in aff_map_raw.items():
            if isinstance(aff_data, tuple):
                recv_cpu, acq_cpu, lima_cpu, other_cpu, netdev_cpu = aff_data[:5]
                rx_netdev = list(aff_data[5]) if len(aff_data) > 5 else []
                lima_node = 0
            elif isinstance(aff_data, dict):
                recv_cpu = aff_data.get('recv_cpu', [])
                acq_cpu = aff_data.get('acq_cpu', CPUMask())
                lima_cpu = aff_data.get('lima_cpu', CPUMask())
                lima_node = aff_data.get('lima_node', 0)
                other_cpu = aff_data.get('other_cpu', CPUMask())
                netdev_cpu = aff_data.get('netdev_cpu', [])
                rx_netdev = list(aff_data.get('rx_netdev', []))
            else:
                msg = 'Invalid affinity data for %s-bit: %s' % (pixel_depth,
                                                                aff_data)
                deb.Error(msg)
                raise ValueError(msg)
            global_aff = GlobalCPUAffinity()
            recv_list = []
            for listeners in recv_cpu:
                recv = RecvCPUAffinity()
                recv.listeners = list(listeners)
                recv_list.append(recv)
            global_aff.recv_cpu = recv_list
            global_aff.acq_cpu = acq_cpu
            global_aff.lima_cpu = lima_cpu
            global_aff.lima_node = lima_node
            global_aff.other_cpu = other_cpu
            ng_aff_list = []
            for name_list, queue_data in netdev_cpu:
                ng_aff = NetDevGroupCPUAffinity()
                ng_aff.name_list = name_list.split(',')
                queue_aff = {}
                for queue, (irq, proc) in queue_data.items():
                    ng_aff_queue = NetDevRxQueueCPUAffinity()
                    ng_aff_queue.irq = irq
                    ng_aff_queue.processing = proc
                    queue_aff[queue] = ng_aff_queue
                ng_aff.queue_affinity = queue_aff
                ng_aff_list.append(ng_aff)
            global_aff.netdev_cpu = ng_aff_list
            global_aff.rx_netdev = rx_netdev
            aff_map[pixel_depth] = global_aff
        return aff_map

    @core.DEB_MEMBER_FUNCT
    def getStringFromPixelDepthCPUAffinityMap(self, aff_map, use_cpu=True):
        pixel_depth_aff_list = []
        def cpu_str(a):
            cpu_list = [str(i) for i in range(128) if NumAffinity(a) & (1 << i)]
            return 'CPU(%s)' % ', '.join(cpu_list)
        def mask_str(a):
            return 'CPUMask(0x%x)' % NumAffinity(a)
        def aff_2_str(a):
            if type(a) in [tuple, list]:
                str_list = list(map(aff_2_str, a))
                if len(str_list) == 1:
                    str_list.append('')
                return '(%s)' % ', '.join(str_list)
            f = cpu_str if use_cpu else mask_str
            return f(a)
        def node_str(a):
            node_list = [str(i) for i in range(1024) if NumAffinity(a) & (1 << i)]
            return 'Node(%s)' % ', '.join(node_list)
        for pixel_depth, global_aff in sorted(aff_map.items()):
            recv_list = []
            for r in global_aff.recv_cpu:
                recv_list.append(r.listeners)
            recv_cpu = aff_2_str(recv_list)
            acq_cpu = aff_2_str(global_aff.acq_cpu)
            lima_cpu = aff_2_str(global_aff.lima_cpu)
            lima_node = node_str(global_aff.lima_node)
            other_cpu = aff_2_str(global_aff.other_cpu)
            netdev_grp_list = []
            for netdev_grp in global_aff.netdev_cpu:
                name_str = ','.join(netdev_grp.name_list)
                queue_list = [('%d: %s' % (q, aff_2_str((a.irq, 
                                                          a.processing))))
                              for q, a in netdev_grp.queue_affinity.items()]
                queue_str = ','.join(queue_list)
                netdev_str = "('%s', {%s})" % (name_str, queue_str)
                netdev_grp_list.append(netdev_str)
            netdev_cpu = '(%s)' % ', '.join(netdev_grp_list)
            aff_data = OrderedDict(recv_cpu=recv_cpu, acq_cpu=acq_cpu,
                                   lima_cpu=lima_cpu, lima_node=lima_node,
                                   other_cpu=other_cpu,
                                   netdev_cpu=netdev_cpu)
            if global_aff.rx_netdev:
                aff_data['rx_netdev'] = str(tuple(global_aff.rx_netdev))
            aff_str_items = ["'%s': %s" % kv for kv in aff_data.items()]
            aff_str = '{' + ', '.join(aff_str_items) + '}'
            pixel_depth_aff_list.append('%d: %s' % (pixel_depth, aff_str))
        return '{%s}' % ', '.join(pixel_depth_aff_list)

    @core.DEB_MEMBER_FUNCT
    def expandPixelDepthRefs(self, aff_map):
        for k, v in aff_map.items():
            if type(v) != str:
                continue
            re_str = '^@(%s)$' % '|'.join(self.__PixelDepth.keys())
            re_obj = re.compile(re_str)
            m = re_obj.match(v)
            if not m:
                err = 'Invalid pixel_depth_cpu_affinity_map entry: %s' % v
                raise ValueError(err)
            o = int(m.group(1))
            v = aff_map[o]
            if type(v) == str:
                raise ValueError('Invalid reference to pixel depth %d' % o)
            aff_map[k] = v

    @core.DEB_MEMBER_FUNCT
    def printPixelDepthCPUAffinityMap(self, aff_map):
        for pixel_depth, global_aff in sorted(aff_map.items()):
            deb.Always('PixelDepth: %d' % pixel_depth)
            self.printGlobalAffinity(global_aff)

    @core.DEB_MEMBER_FUNCT
    def printGlobalAffinity(self, global_aff):
        def A(x):
            return hex(NumAffinity(x))
        for i, r in enumerate(global_aff.recv_cpu):
            s = "RecvCpu[%d]:" % i
            s += " listeners=%s" % [A(x) for x in r.listeners]
            deb.Always('  ' + s)
        acq, lima_cpu, lima_node, other = (global_aff.acq_cpu,
                                           global_aff.lima_cpu,
                                           global_aff.lima_node,
                                           global_aff.other_cpu)
        deb.Always('  AcqCpu=%s, LimaCpu=%s, LimaNode=%s, OtherCpu=%s' %
                   (A(acq), A(lima_cpu), A(lima_node), A(other)))
        for netdev_grp in global_aff.netdev_cpu:
            s = "NetDevGroupCpu[%s]: {" % ','.join(netdev_grp.name_list)
            l = []
            for queue, queue_aff in netdev_grp.queue_affinity.items():
                l.append('%d: (%s, %s)' % (queue, A(queue_aff.irq), 
                                           A(queue_aff.processing)))
            s += ','.join(l) + "}"
            deb.Always('  ' + s)
        if global_aff.rx_netdev:
            s = "RxNetDev=%s" % (global_aff.rx_netdev,)
            deb.Always('  ' + s)

    @core.DEB_MEMBER_FUNCT
    def read_pixel_depth_cpu_affinity_map(self, attr):
        aff_map = self.cam.getPixelDepthCPUAffinityMap()
        aff_str = self.getStringFromPixelDepthCPUAffinityMap(aff_map)
        deb.Return("aff_str=%s" % aff_str)
        attr.set_value(aff_str)

    @core.DEB_MEMBER_FUNCT
    def write_pixel_depth_cpu_affinity_map(self, attr):
        aff_str = attr.get_write_value()
        deb.Param("aff_str=%s" % aff_str)
        aff_map = self.getPixelDepthCPUAffinityMapFromString(aff_str)
        self.printPixelDepthCPUAffinityMap(aff_map)
        self.cam.setPixelDepthCPUAffinityMap(aff_map)

    @core.DEB_MEMBER_FUNCT
    def clearAllBuffers(self):
        buffer = self.cam.getBuffer()
        buffer.clearAllBuffers()

    @core.DEB_MEMBER_FUNCT
    def releaseBuffers(self):
        buffer = self.cam.getBuffer()
        buffer.releaseBuffers()


#------------------------------------------------------------------
#    SlsDetector base class
#------------------------------------------------------------------

class SlsDetectorClass(PyTango.DeviceClass):

    class_property_list = {}

    device_property_list = {
        'config_fname':
        [PyTango.DevString,
         "Path to the SlsDetector config file",[]],
        'full_config_fname':
        [PyTango.DevString,
         "In case of partial configuration, path to the full config file",[]],
        'detector_id':
        [PyTango.DevUShort,
         "Detector ID in multi-detector environment", 0],
        'initial_acq_params':
        [PyTango.DevString,
         "Initial acquisition parameters: "
         "acq_expo_time=0.01,acq_nb_frames=10,...", ""],
        'tolerate_lost_packets':
        [PyTango.DevBoolean,
         "Initial tolerance to lost packets", True],
        'pixel_depth_cpu_affinity_map':
        [PyTango.DevVarStringArray,
         "Default PixelDepthCPUAffinityMap as Python string(s) defining a dict: "
         "{<pixel_depth>: <global_affinity>}, being global_affinity a tuple: "
         "(<recv_list>, <acq>, <lima>, <other>, <netdev_grp_list>"
         "[, <rx_netdev>]), where recv_list is a list of tuples of "
         "listeners affinities, acq, lima and other are affinities, "
         "netdev_grp_list is a list of tuples in the form: "
         "(<comma_separated_netdev_name_list>, <rx_queue_affinity_map>), the "
         "latter in the form of: {<queue>: (<irq>, <processing>)}, and "
         "rx_netdev is an optional list of Rx netdev names. "
         "Each affinity can be expressed by one of the functions: CPUMask(mask) "
         "or CPU(<cpu1>[, ..., <cpuN>]) for independent CPU enumeration", []],
        'buffer_max_memory':
        [PyTango.DevString,
         "The maximum memory (percent) for image packet buffers (Fifo length), "
         "similar to LimaCCDs.BufferMaxMemory", []],
        'buffer_resize_policy':
        [PyTango.DevString,
         "The initial packet Fifo Resize Policy [Auto|Manual|Max]", []],
        'buffer_packet_fifo_depth':
        [PyTango.DevString,
         "The initial packet Fifo length (implies Manual ResizePolicy)", []],
        }

    cmd_list = {
        'getAttrStringValueList':
        [[PyTango.DevString, "Attribute name"],
         [PyTango.DevVarStringArray, "Authorized String value list"]],
        'putCmd':
        [[PyTango.DevString, "SlsDetector command"],
         [PyTango.DevVoid, ""]],
        'getCmd':
        [[PyTango.DevString, "SlsDetector command"],
         [PyTango.DevString, "SlsDetector response"]],
        'getStats':
        [[PyTango.DevString, "recv_idx(-1=all):stats_name"],
         [PyTango.DevVarDoubleArray, "Statistics: min, max, ave, std, n"]],
        'getStatsHistogram':
        [[PyTango.DevString, "recv_idx(-1=all):stats_name"],
         [PyTango.DevVarDoubleArray, "[[bin, count], ...]"]],
        'clearAllBuffers':
        [[PyTango.DevVoid, ""],
         [PyTango.DevVoid, ""]],
        'releaseBuffers':
        [[PyTango.DevVoid, ""],
         [PyTango.DevVoid, ""]],
        }

    attr_list = {
        'config_fname':
        [[PyTango.DevString,
          PyTango.SCALAR,
          PyTango.READ]],
        'hostname_list':
        [[PyTango.DevString,
          PyTango.SPECTRUM,
          PyTango.READ, 64]],
        'type':
        [[PyTango.DevString,
          PyTango.SCALAR,
          PyTango.READ]],
        'dac_name_list':
        [[PyTango.DevString,
          PyTango.SPECTRUM,
          PyTango.READ, 64]],
        'dac_name_list_mv':
        [[PyTango.DevString,
          PyTango.SPECTRUM,
          PyTango.READ, 64]],
        'temp_name_list':
        [[PyTango.DevString,
          PyTango.SPECTRUM,
          PyTango.READ, 64]],
        'high_voltage':
        [[PyTango.DevLong,
          PyTango.SCALAR,
          PyTango.READ_WRITE]],
        'pixel_depth':
        [[PyTango.DevString,
          PyTango.SCALAR,
          PyTango.READ_WRITE]],
        'raw_mode':
        [[PyTango.DevBoolean,
          PyTango.SCALAR,
          PyTango.READ_WRITE]],
        'max_frame_rate':
        [[PyTango.DevDouble,
          PyTango.SCALAR,
          PyTango.READ]],
        'skip_frame_freq':
        [[PyTango.DevULong,
          PyTango.SCALAR,
          PyTango.READ_WRITE]],
        'skip_frame_idx':
        [[PyTango.DevULong,
          PyTango.SCALAR,
          PyTango.READ_WRITE]],
        'frame_period':
        [[PyTango.DevDouble,
          PyTango.SCALAR,
          PyTango.READ]],
        'nb_det_frames':
        [[PyTango.DevLong,
          PyTango.SCALAR,
          PyTango.READ]],
        'nb_det_triggers':
        [[PyTango.DevLong,
          PyTango.SCALAR,
          PyTango.READ]],
        'tolerate_lost_packets':
        [[PyTango.DevBoolean,
          PyTango.SCALAR,
          PyTango.READ_WRITE]],
        'pixel_depth_cpu_affinity_map':
        [[PyTango.DevString,
          PyTango.SCALAR,
          PyTango.READ_WRITE]],
        'stats_do_hist':
        [[PyTango.DevBoolean,
          PyTango.SCALAR,
          PyTango.READ_WRITE]],
        'buffer_max_memory':
        [[PyTango.DevShort,
          PyTango.SCALAR,
          PyTango.READ_WRITE]],
        'buffer_max_nb_buffers':
        [[PyTango.DevLong,
          PyTango.SCALAR,
          PyTango.READ]],
        'buffer_resize_policy':
        [[PyTango.DevString,
          PyTango.SCALAR,
          PyTango.READ_WRITE]],
        'buffer_packet_fifo_depth':
        [[PyTango.DevLong,
          PyTango.SCALAR,
          PyTango.READ_WRITE]],
        'last_frame_caught':
        [[PyTango.DevLong,
          PyTango.SCALAR,
          PyTango.READ]],
        }

    def __init__(self,name) :
        PyTango.DeviceClass.__init__(self,name)
        self.set_type(name)


#----------------------------------------------------------------------------
# Deactivate modules in partial config
#----------------------------------------------------------------------------

def check_partial_config(config_name, full_config_name):
    if full_config_fname:
        p = Process(target=setup_partial_config,
                    args=(config_fname, full_config_fname))
        p.start()
        p.join()
    
def setup_partial_config(config_fname, full_config_fname):
    import re

    cam = SlsDetectorHw.Camera(full_config_fname)
    full_hostname_list = cam.getHostnameList()
    print('Full config: %s' % ','.join(full_hostname_list))
    host_re_str = '([A-Za-z0-9]+)+?'
    host_re_obj = re.compile(host_re_str)
    re_obj = re.compile('^[ \\t]*hostname[ \\t]+(%s[^# ]+)' % host_re_str)
    partial_hostname_list = []
    with open(config_fname) as f:
        for l in f:
            m = re_obj.match(l)
            if m:
                s = m.groups()[0]
                partial_hostname_list = host_re_obj.findall(s)
                break
    print('Partial config: %s' % ','.join(partial_hostname_list))
    for i, n in enumerate(full_hostname_list):
        if n not in partial_hostname_list:
            print('Disabling: %s (%d)' % (n, i))
            cam.setModuleActive(i, False)
    print('Partial config: Done!')


#----------------------------------------------------------------------------
# Plugin
#----------------------------------------------------------------------------
_SlsDetectorCam = None
_SlsDetectorHwInter = None
_SlsDetectorControl = None
    
def set_slsdetector_objs(cam, hwinter, control):
    global _SlsDetectorCam, _SlsDetectorHwInter, _SlsDetectorControl
    _SlsDetectorCam = cam
    _SlsDetectorHwInter = hwinter
    _SlsDetectorControl = control
    
def get_slsdetector_objs():
    return _SlsDetectorCam, _SlsDetectorHwInter, _SlsDetectorControl
