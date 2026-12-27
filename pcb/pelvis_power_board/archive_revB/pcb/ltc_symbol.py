"""Analog Devices LTC3891FE, 3891fa pp. 2, 9-10. FE exposed TSSOP numbering."""
from pathlib import Path
pins='TRACK/SS FREQ PLLIN/MODE SGND SGND RUN SENSE- SENSE+ VFB ITH PGOOD TG SW BOOST BG INTVCC EXTVCC PGND VIN ILIM SGND'.split()
def generate(B):
    rows=[]
    for i,name in enumerate(pins,1):
        x,a,y=(-15.24,0,12.7-2.54*(i-1)) if i<=10 else (15.24,180,12.7-2.54*(21-i))
        ty={11:'open_collector',12:'output',15:'output',16:'power_out',19:'power_in',4:'power_in',5:'power_in',18:'power_in',21:'power_in'}.get(i,'passive')
        rows.append(f'(pin {ty} line (at {x} {y:.3f} {a})(length 3.81)(name "{name}" (effects(font(size 1.27 1.27))))(number "{i}" (effects(font(size 1.27 1.27)))))')
    fields=['U','LTC3891FE','Package_SO:TSSOP-20-1EP_4.4x6.5mm_P0.65mm_EP2.15x3.35mm','https://www.analog.com/media/en/technical-documentation/data-sheets/3891fa.pdf']
    prop=''.join(f'(property "{k}" "{v}"(at 0 {19.05-i*2.54:.2f} 0)(effects(font(size 1.27 1.27))))' for i,(k,v) in enumerate(zip(('Reference','Value','Footprint','Datasheet'),fields)))
    (B/'ALICE_B.kicad_sym').write_text('(kicad_symbol_lib(version 20251024)(generator "kicad_symbol_editor")\n\t(symbol "LTC3891FE"(pin_names(offset 1.27))(exclude_from_sim no)(in_bom yes)(on_board yes)'+prop+'(symbol "LTC3891FE_0_1"(rectangle(start -11.43 15.24)(end 11.43 -15.24)(stroke(width 0.254)(type default))(fill(type background))))(symbol "LTC3891FE_1_1"'+''.join(rows)+')\n\t)\n)')

