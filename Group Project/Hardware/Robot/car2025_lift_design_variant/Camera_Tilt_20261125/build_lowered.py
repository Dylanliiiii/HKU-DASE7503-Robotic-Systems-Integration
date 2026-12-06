"""Create the two user-requested lowered 15-degree variants, keeping all originals."""
from build_variants import *

def snapshot():
    names=['adapter.SLDPRT','adapter 15 degree.SLDPRT','adapter 10 degree.SLDPRT',
           'adapter 5 degree.SLDPRT','adapter_15degree.SLDPRT','car.SLDASM',
           'Lift_Design/Lift_Assembly_Compact50.SLDASM']
    return {n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in names if (ROOT/n).exists()}

if __name__=='__main__':
    baseline=snapshot()
    record=HERE/'lowered_original_hashes.json'
    assert not record.exists(),'A lowered build has already started; inspect before repeating'
    record.write_text(json.dumps(baseline,indent=2),encoding='utf-8')
    for drop in (5,10):
        result=build(15,drop)
        (HERE/f'build_lowered_{drop}.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    assert snapshot()==baseline,'An original source file changed'
