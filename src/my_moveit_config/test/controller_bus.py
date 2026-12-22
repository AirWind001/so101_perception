"""Run the real ros2_control plugin against a disposable serial emulator only."""
import os
import pty
import select
import signal
import struct
import subprocess
import sys
import time
from pathlib import Path

case = sys.argv[1] if len(sys.argv) > 1 else 'clear'
serial_cases = ('bad_checksum','bad_status','bad_frame','partial','burst')
jaw_cases = ('jaw_check','jaw_return','jaw_release','jaw_open','jaw_off','jaw_wrong_arm')
start_cases = {'below':923, 'edge':925, 'above':1101, 'low':926, 'high':1100, 'former':965}
recovery_cases=('recover','recover_check','recover_changed','recover_release','recover_drift')
assert case in ('passive','delay','timeout') or case in recovery_cases or case in start_cases or case in jaw_cases or case in ('five','rviz') or case in serial_cases or case in ['reboot','far_wrist','lag','shuttle','clear','contact','fault','adjusted','outside','return','release','wrong_release','return_fault']
master, slave = pty.openpty()
port = os.ttyname(slave)
assert port.startswith('/dev/pts/')
initial = [2015,941,3048,2861,2048,2044] if case == 'contact' else [2015,941,2977,2750,2048,2044]
if case in ('adjusted', 'outside'):
    initial = [2016,941,2976,2754,2047,2044 if case == 'adjusted' else 2120]
if case in start_cases or case in ("delay","timeout","shuttle","lag","reboot","far_wrist","five","rviz"):
    initial = [2015,945,2977,2750,2047,2044]
if case in ('reboot','far_wrist'):
    initial = [2015,946,2977,2713 if case=='reboot' else 2693,2047,2044]
if case in start_cases:
    initial = [2015,start_cases[case],2977,2750,2047,2044]
if case=='high':
    initial = [2130,1100,2900,2660,2150,2044]
injected = 0
fault_at = None
returning = case in jaw_cases or case in serial_cases or case in ('return','release','wrong_release','return_fault')
if returning:
    held = [2011,1574,2531,2507,2048,2044]
    initial = [2015,1580,2557,2516,2047,2044]
    if case == 'release':
        initial = held = [2016,941,2976,2754,2047,2044]
if case in ('five','rviz'):
    initial = [2015,946,2977,2713,2047,2045]
if case in jaw_cases:
    held = [2011,1574,2531,2507,2048,2045]
    initial = [2013,1580,2557,2515,2047,2045]
    if case=='jaw_release':
        held = [2016,941,2976,2754,2047,2045]
        initial = [2013,941,2979,2750,2047,2044]
    if case=='jaw_open':
        held[5] = 2049
    if case=='jaw_wrong_arm':
        held[1] += 1
if case in recovery_cases:
    returning=True
    held=[2013,1295,2726,2619,2047,2045]
    initial=[2014,1296,2747,2627,2047,2045]
    if case=='recover_changed': held[1]+=1
    if case=='recover_drift': initial[2]+=8
registers = {}
for j,(lo,hi,off) in enumerate([(710,3454,-1813),(846,3273,-908),(839,3051,-1777),
                                  (799,3142,-1551),(0,4095,575),(2038,3528,632)],1):
    b = registers[j] = bytearray(90)
    struct.pack_into('<HB',b,3,777,j)
    struct.pack_into('<HH',b,9,lo,hi)
    struct.pack_into('<H',b,31,2048-off if off<0 else off)
    struct.pack_into('<H',b,48,500)
    struct.pack_into('<H',b,56,initial[j-1])
    if returning:
        b[40]=int(not (case=="jaw_off" and j==6))
        struct.pack_into('<H',b,42,held[j-1])
    b[62],b[63]=120,32
goals=[]
writes=[]
data=bytearray()
start=time.monotonic()
path=Path('log')/('controller-'+case+'.log')
path.parent.mkdir(exist_ok=True)
with path.open('w') as output:
    cmd=['ros2','launch','my_moveit_config','controlled_home.launch.py','port:='+port]
    if returning:
        mode = 'release' if 'release' in case else 'return'
        if case=='jaw_check': mode='check'
        if case in recovery_cases and case!='recover_release':
            mode='recover_check' if case=='recover_check' else 'recover'
        cmd=['ros2','run','so101_hardware','return_sit',mode,port,str(Path.home()/
              '.cache/huggingface/lerobot/calibration/robots/so_follower/my_awesome_follower_arm.json')]
    client=None
    if case in start_cases or case in ("delay","timeout","shuttle","lag","reboot","far_wrist","five","rviz"):
        cmd.append('shuttle:=true')
    if case=='passive':
        cmd=['ros2','launch','my_moveit_config','real_moveit.launch.py','port:='+port]
    if case in ('delay','rviz'):
        cmd.append('rviz:=true')
    proc=subprocess.Popen(cmd,stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
    try:
        if case in start_cases or case in ("delay","timeout","shuttle","lag","reboot","far_wrist","five","rviz"):
            client=subprocess.Popen([sys.executable,'-B',str(Path(__file__).with_name('rviz_roundtrip.py'))],
                env=dict(os.environ,SO101_TEST_CASE=case,ROS_DOMAIN_ID='83',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'),
                stdout=output,stderr=subprocess.STDOUT)
        stopping = False
        while proc.poll() is None:
            if case=='passive' and not stopping and time.monotonic()-start>18 and 'Ready to take commands for planning group ur_manipulator' in path.read_text():
                stopping=True
                proc.send_signal(signal.SIGINT)
            if client and client.poll() is not None and not stopping:
                # Service final reads until ros2_control actually closes the port.
                stopping = True
                proc.send_signal(signal.SIGINT)
            if time.monotonic()-start > (240 if case in ('five','rviz') else 90):
                raise TimeoutError('No controller result')
            if not select.select([master],[],[],.05)[0]:
                continue
            data.extend(os.read(master,1024))
            while len(data)>=4 and len(data)>=data[3]+4:
                n=data[3]+4
                packet=data[:n]
                del data[:n]
                assert packet[:2]==b'\xff\xff' and sum(packet[2:])&255==255
                motor,_,op,addr,size=packet[2:7]
                if op==2:
                    if case=='delay' and len(goals)>=160 and not injected and motor==3:
                        time.sleep(.040)
                        injected+=1
                    if case=='timeout' and len(goals)==30 and motor<=3:
                        time.sleep(.032)
                        injected+=1
                    if case in ('fault','return_fault') and len(goals)>=15:
                        registers[1][40]=0
                    reply=bytearray([255,255,motor,size+2,0])+registers[motor][addr:addr+size]
                    reply.append((~sum(reply[2:]))&255)
                    if case=='reboot' and motor==3 and addr==40 and size==1 and registers[3][40] and not injected:
                        reply[-1]^=1
                        injected+=1
                    if case in serial_cases and motor==3 and (len(goals)==15 or (case=='burst' and len(goals)==16)):
                        injected+=1
                        fault_at = len(goals)
                        if case=='bad_checksum' or (case=='burst' and injected in (1,3)):
                            reply[-1]^=1
                        elif case=='bad_status':
                            reply[4]=4
                            reply[-1]=(~sum(reply[2:-1]))&255
                        elif case=='bad_frame':
                            reply[0]=0
                        elif case=='partial':
                            reply=reply[:5]
                    os.write(master,reply)
                    continue
                assert op==0x83 and motor==254 and (addr,size) in [(40,1),(42,6),(48,2)]
                writes.append(addr)
                for i in range(7,n-1,size+1):
                    b=registers[packet[i]]
                    b[addr:addr+size]=packet[i+1:i+1+size]
                    if addr==42 and b[40]:
                        b[56:58]=b[42:44]
                        if case=='recover':
                            j=packet[i]-1
                            lift=struct.unpack_from('<H',registers[2],42)[0]
                            offset=round((initial[j]-held[j])*(lift-941)/(1295-941))
                            struct.pack_into('<H',b,56,struct.unpack_from('<H',b,42)[0]+offset)
                        if case=="lag" and packet[i]==3:
                            tick=struct.unpack_from('<H',b,42)[0]
                            struct.pack_into('<H',b,56,tick+round(26*(2976-tick)/445))
                if addr==42:
                    goals.append([struct.unpack_from('<H',b,42)[0] for b in registers.values()])
                    assert goals[-1][-1]==initial[-1]
    finally:
        if client and client.poll() is None:
            client.terminate()
            client.wait(timeout=5)
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try: proc.wait(timeout=9)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGKILL)
                proc.wait()
        os.close(master)
        os.close(slave)
s=path.read_text()
print(case,len(writes),'writes',len(goals),'goals',goals[-1:] or 'none',path)
if case=='passive':
    assert not writes and 'Ready to take commands for planning group ur_manipulator' in s
    assert 'hidden control Execute' in s and 'hidden control Plan' in s
    assert 'exit code -11' not in s and 'process has died' not in s
elif case=='timeout':
    assert injected==3 and len(goals)==30 and 'Feedback acquisition exceeded' in s
elif case=='delay':
    assert injected==1 and 'RVIZ ROUNDTRIP VERIFIED' in s and 'Communication stopped' not in s
    assert goals[-1]==[2016,941,2976,2754,2047,2044]
    assert all(abs(x-y)<=7 for a,b in zip(goals,goals[1:]) for x,y in zip(a,b))
elif case=='recover':
    assert proc.returncode==0 and 'Adjusted sitting reached' in s,s
    assert goals[-1]==[2016,941,2976,2754,2047,2045]
    assert all(w==42 for w in writes) and all(b[40] for b in registers.values())
    assert all(abs(x-y)<=4 for a,b in zip([held]+goals,goals) for x,y in zip(a,b))
elif case=='recover_check':
    assert proc.returncode==0 and not writes and 'Recovery path checked' in s,s
elif case in recovery_cases:
    assert proc.returncode!=0 and not writes and 'Stopped:' in s,s
elif case in ('jaw_open','jaw_off','jaw_wrong_arm'):
    assert proc.returncode!=0 and not writes and ('Expected torque on' in s or 'Unexpected torque' in s),s
elif case=='jaw_check':
    assert proc.returncode==0 and not writes and 'Return checked' in s,s
elif case=='jaw_return':
    assert proc.returncode==0 and goals[-1]==[2016,941,2976,2754,2047,2045],s
    assert all(w==42 for w in writes)
    assert all(abs(x-y)<=4 for a,b in zip([held]+goals,goals) for x,y in zip(a,b))
elif case=='jaw_release':
    assert proc.returncode==0 and writes==[40] and all(not reg[40] for reg in registers.values()),s
elif case in ('five','rviz'):
    home=[2011,1574,2531,2507,2048,2045]
    sit=[2016,941,2976,2754,2047,2045]
    assert 'RVIZ ROUNDTRIP VERIFIED' in s and 'Communication stopped' not in s
    if case=='rviz':
        assert 'Ready to take commands for planning group ur_manipulator' in s
    assert [g for g in goals if g in (home,sit)]==[home,sit]*(2 if case=='rviz' else 5)
    assert writes.count(40)==1 and all(reg[40] for reg in registers.values())
    assert all(abs(u-v)<=8 for a,b in zip(goals,goals[1:]) for u,v in zip(a,b))
elif case in ('shuttle','lag','reboot','far_wrist','low','high','former'):
    if case=='reboot':
        assert injected==1 and 'Recovered verified read from motor 3 register 40 count 1' in s
    assert 'RVIZ ROUNDTRIP VERIFIED' in s and 'Communication stopped' not in s
    assert [2011,1574,2531,2507,2048,2044] in goals
    assert goals[0]==initial and goals[-1]==[2016,941,2976,2754,2047,2044]
    assert writes.count(40)==1 and all(reg[40] for reg in registers.values())
    assert all(abs(u-v)<=8 for a,b in zip(goals,goals[1:]) for u,v in zip(a,b))
elif case in ('below','edge','above'):
    assert f'shoulder_lift={initial[1]} ticks (926..1100)' in s and not writes
elif case in serial_cases:
    expected={'bad_status':'Status byte 4','bad_frame':'Unexpected frame','bad_checksum':'Repeated checksum','partial':'Reply timeout','burst':'Repeated checksum'}
    assert proc.returncode!=0 and expected[case] in s and 'motor 3' in s,s
    assert injected=={'bad_checksum':2,'burst':3}.get(case,1)
    # An encoder poll can occur without a new tick command.
    assert len(goals)==fault_at and all(w==42 for w in writes)
elif case=='return':
    assert proc.returncode==0 and goals[-1]==[2016,941,2976,2754,2047,2044],s
    assert all(w==42 for w in writes)
    assert all(abs(x-y)<=4 for a,b in zip([held]+goals,goals) for x,y in zip(a,b))
elif case=='release':
    assert proc.returncode==0 and writes==[40] and all(not reg[40] for reg in registers.values()),s
elif case=='wrong_release':
    assert proc.returncode!=0 and not writes and 'Unexpected torque or held goal' in s,s
elif case in ('clear','adjusted'):
    assert 'HOME ACTION VERIFIED' in s and goals[0]==initial and len(goals)>100
    assert writes[:3]==[48,42,40]
    assert all(abs(u-v)<=8 for a,b in zip(goals,goals[1:]) for u,v in zip(a,b))
elif case=='outside':
    assert 'Outside seated start: gripper' in s and not writes
    assert 'Activation rejected' in s
elif case=='contact':
    assert 'Home preflight: MoveIt contact' in s and not writes
    assert 'Activation rejected' in s and 'terminate called' not in s
else:
    assert 'Lost torque' in s and len(goals)==15 and 'HOME ACTION VERIFIED' not in s
print('PASS')
