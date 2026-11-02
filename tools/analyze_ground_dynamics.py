"""Analyze real steady and pulse captures and render a standard scientific chart."""
import argparse
import json
from pathlib import Path

from ground_dynamics_metrics import steady_metrics,pulse_metrics


def plot(steady,pulses,stem):
    from reportlab.graphics.shapes import Drawing,String,Line
    from reportlab.graphics.charts.lineplots import LinePlot
    from reportlab.graphics import renderSVG,renderPDF
    from reportlab.lib import colors
    import pypdfium2
    drawing=Drawing(1120,790)
    drawing.add(String(65,760,'Ground steady travel and short-pulse repeatability',
                       fontName='Helvetica-Bold',fontSize=18))
    drawing.add(String(65,738,'Encoder-derived quantities only; external distance and angle were not measured',fontSize=11))
    colorset=[colors.HexColor('#007D7E'),colors.HexColor('#B65D2B'),colors.HexColor('#7C8490')]
    chart=LinePlot();chart.x=65;chart.y=435;chart.width=1000;chart.height=240
    chart.data=[[(r['elapsed_s'],r['speed_magnitude_mm_s']) for r in s['plot_bins']] for s in steady]
    chart.data += [[(3,150),(20,150)]]
    chart.xValueAxis.valueMin=3;chart.xValueAxis.valueMax=20
    chart.yValueAxis.valueMin=140;chart.yValueAxis.valueMax=160
    chart.yValueAxis.valueSteps=[140,145,150,155,160]
    for i,color in enumerate(colorset):chart.lines[i].strokeColor=color;chart.lines[i].strokeWidth=1
    drawing.add(chart)
    drawing.add(String(65,694,'Steady speed (100 ms count intervals, mm/s; reverse plotted as magnitude)',fontName='Helvetica-Bold',fontSize=12))
    for i,label in enumerate(('Forward','Reverse','Target 150 mm/s')):
        x=65+i*265;drawing.add(Line(x,405,x+22,405,strokeColor=colorset[i]))
        drawing.add(String(x+30,401,label,fontSize=10))
    drawing.add(String(850,400,'Time since first active sample (s)',fontSize=10))
    chart=LinePlot();chart.x=65;chart.y=95;chart.width=1000;chart.height=235
    groups=pulses['groups']
    chart.data=[[(g['seconds'],g['mean_encoder_progress_mm']) for g in groups if g['direction']==direction]
                for direction in ('forward','reverse')]
    chart.data += [[(.5,75),(1,150),(2,300)]]
    chart.xValueAxis.valueMin=0;chart.xValueAxis.valueMax=2.2
    chart.xValueAxis.valueSteps=[0,.5,1,1.5,2]
    chart.yValueAxis.valueMin=0;chart.yValueAxis.valueMax=320
    chart.yValueAxis.valueSteps=[0,75,150,225,300]
    for i,color in enumerate(colorset):chart.lines[i].strokeColor=color;chart.lines[i].strokeWidth=1.5
    drawing.add(chart)
    for g in groups:
        x=65+1000*g['seconds']/2.2
        y=95+235*g['mean_encoder_progress_mm']/320
        error=235*g['sample_std_encoder_progress_mm']/320
        color=colorset[0 if g['direction']=='forward' else 1]
        drawing.add(Line(x,y-error,x,y+error,strokeColor=color))
        for at in (y-error,y+error):drawing.add(Line(x-5,at,x+5,at,strokeColor=color))
    drawing.add(String(65,350,'Stopped encoder travel (mm), five repetitions; error bars = sample standard deviation',
                       fontName='Helvetica-Bold',fontSize=12))
    for i,label in enumerate(('Forward mean','Reverse mean','Ideal 150 mm/s x time')):
        x=65+i*265;drawing.add(Line(x,62,x+22,62,strokeColor=colorset[i]))
        drawing.add(String(x+30,58,label,fontSize=10))
    drawing.add(String(905,35,'Command duration (s)',fontSize=10))
    renderSVG.drawToFile(drawing,str(stem.with_suffix('.svg')))
    pdf=pypdfium2.PdfDocument(renderPDF.drawToString(drawing));page=pdf[0]
    bitmap=page.render(scale=1.3);bitmap.to_pil().save(stem.with_suffix('.png'))
    bitmap.close();page.close();pdf.close()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('steady',type=Path);parser.add_argument('rapid',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    captures=[json.loads(p.read_text(encoding='utf-8')) for p in (args.steady,args.rapid)]
    if not all(c['completed'] for c in captures):raise ValueError('Incomplete hardware capture')
    steady,pulses=steady_metrics(captures[0]),pulse_metrics(captures[1])
    args.output.with_suffix('.json').write_text(json.dumps({'steady':steady,'pulses':pulses},
        ensure_ascii=False,indent=2),encoding='utf-8')
    plot(steady,pulses,args.output)
    print(json.dumps({'steady':[{k:v for k,v in s.items() if k!='plot_bins'} for s in steady],
                      'pulse_groups':pulses['groups']},ensure_ascii=False,indent=2))


if __name__=='__main__':main()
