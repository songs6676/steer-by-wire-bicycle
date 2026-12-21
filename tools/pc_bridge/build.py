"""Build both halves and run offline tests. No hardware I/O."""
from pathlib import Path
from datetime import datetime
import sys,os,subprocess,shutil,json,hashlib
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'bicycle/Integrated'))
from build_release import find_program,check_image

def main():
    cmake=find_program('cmake.exe','cmake');arm=find_program('arm-none-eabi-gcc.exe','gnu-tools-for-stm32')
    ninja=find_program('ninja.exe','ninja');gcc=find_program('gcc.exe')
    env=os.environ.copy();env['PATH']=os.pathsep.join([str(x.parent) for x in (cmake,arm,ninja,gcc)]+[env.get('PATH','')])
    out=ROOT/'output/firmware'/datetime.now().strftime('pc-bridge-%Y%m%d-%H%M%S')
    out.mkdir(parents=True,exist_ok=False)
    build=ROOT/'tools/pc_bridge/build';build.mkdir(exist_ok=True)
    lines=[]
    def run(cmd):
        cmd=[str(x.relative_to(ROOT)) if isinstance(x,Path) and x.is_relative_to(ROOT) else str(x) for x in cmd]
        result=subprocess.run(cmd,cwd=ROOT,env=env,encoding='utf-8',errors='replace',capture_output=True)
        lines.extend([subprocess.list2cmdline(cmd),result.stdout,result.stderr])
        (out/'verification.log').write_text('\n'.join(lines),encoding='utf-8')
        if result.returncode:raise RuntimeError(result.stdout+result.stderr)
        return result.stdout
    sources=['tools/pc_bridge/native.c','bicycle/Integrated/steering.c','bicycle/Integrated/dm_protocol.c','bicycle/Bringup/inputs_math.c']
    flags=['-std=c11','-Wall','-Wextra','-Werror','-Ibicycle/Integrated','-Ibicycle/Bringup']
    run([gcc,*flags,'-O2','-shared','-static-libgcc',*sources,'-lm','-o',build/'controller.dll'])
    run([gcc,*flags,'-O2','bicycle/Integrated/tests/control_test.c',*sources[1:],'-lm','-o',build/'control_test.exe'])
    print(run([build/'control_test.exe']))
    run([gcc,*flags,'-fanalyzer','-c',sources[0],'-o',build/'native.analysis.o'])
    run([cmake,'-S','bicycle/PCBridge','-B','bicycle/PCBridge/build','-G','Ninja'])
    run([cmake,'--build','bicycle/PCBridge/build'])
    firmware=ROOT/'bicycle/PCBridge/build'
    info=check_image(firmware/'board_pc_inputs.bin',firmware/'board_pc_inputs.hex')
    symbols=run([arm.parent/'arm-none-eabi-nm.exe',firmware/'board_pc_inputs.elf'])
    if any(x in symbols for x in ['HAL_CAN_Init','steering_tick','RobotTask','dm_enable_frame']):
        raise RuntimeError('Input firmware unexpectedly includes motor control')
    print(run([sys.executable,'-X','utf8','-m','unittest','discover','-s','tools/pc_bridge','-p','test_*.py','-v']))
    files={}
    for source in [*(firmware/('board_pc_inputs.'+ext) for ext in ('bin','hex','elf')),build/'controller.dll']:
        shutil.copy2(source,out/source.name)
        files[source.name]=hashlib.sha256(source.read_bytes()).hexdigest()
    manifest={'created':datetime.now().astimezone().isoformat(),'purpose':'PC bridge bench input firmware and shared controller',
              'flashed':False,'motion_tested':False,'image':info,'sha256':files,
              'sources':{}}
    manifest['sources']={str(q):hashlib.sha256(q.read_bytes()).hexdigest() for q in
                        [*Path('tools/pc_bridge').glob('*.py'),*Path('tools/pc_bridge').glob('*.c'),*Path('bicycle/PCBridge').glob('*.c'),Path('bicycle/PCBridge/CMakeLists.txt'),*(Path(s) for s in sources[1:]),Path('bicycle/Integrated/steer_config.h')]}
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    print('PACKAGED:',out)
if __name__=='__main__':main()
