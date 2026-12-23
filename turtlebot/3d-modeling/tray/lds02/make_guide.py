import pymupdf as m,json,math
from pathlib import Path
d=m.open()
import sys
src=m.open(sys.argv[1])
u=72/25.4
ink=(.07,.16,.23);teal=(.01,.42,.41);red=(.82,.20,.07);line=(.64,.73,.75)
def page(k,title):
 global p
 p=d.new_page(width=210*u,height=297*u)
 p.insert_font(fontname='KR',fontfile='C:/Windows/Fonts/malgun.ttf')
 p.insert_font(fontname='KB',fontfile='C:/Windows/Fonts/malgunbd.ttf')
 txt(14,15,'TURTLEBOT3   /   WAFFLE PI      +      LDS-02                                     TRAY    •    0'+str(k)+'    /    03',9,teal,True)
 txt(14,28,title,19,ink,True)
 ln(14,34,196,34)
def txt(x,y,s,size=10,col=ink,b=False):
 font='KB' if b else 'KR'
 length=m.Font(fontfile='C:/Windows/Fonts/malgun'+('bd' if b else '')+'.ttf').text_length(s,fontsize=size)/u
 if x+length>203: print('overflow',x+length,s)
 p.insert_text((x*u,y*u),s,fontname=font,fontsize=size,color=col)
def ln(a,b,c,e,col=line,w=.65):
 p.draw_line((a*u,b*u),(c*u,e*u),color=col,width=w)
def rect(x,y,w,h,col=line):
 p.draw_rect(m.Rect(x*u,y*u,(x+w)*u,(y+h)*u),color=col,width=.7)
def circ(x,y,r,col=teal,w=1):
 p.draw_circle((x*u,y*u),r*u,color=col,width=w)
def para(y,h,*lines):
 txt(14,y,h,12,teal,True)
 for i,s in enumerate(lines):txt(14,y+7+5.7*i,s,9.8)
page(1,'순정 상판에서 체결 구멍 4곳 찾기')
txt(14,43,'위에서 본 모습입니다. 카메라가 있는 앞쪽을 오른쪽으로 놓고 주황색 원 안의 빈 구멍을 사용하세요.',10)
clip=m.Rect(165,508,449,791)
dest=m.Rect(31*u,49*u,179*u,(49+148*283/284)*u)
p.show_pdf_page(dest,src,40,clip=clip)
for x,y in json.loads(Path('measurement.json').read_text())['drawing_centers_pt']:
 xx=31+(x-165)*148/284; yy=49+(y-508)*148/284
 circ(xx,yy,2.55,red,1.5)
 off=10 if x>307 else -10
 ln(xx,yy+math.copysign(2.6,y-650),xx+off,yy+math.copysign(15,y-650),red,1.2)
txt(180,124,'앞쪽',10,red,True);txt(180,130,'카메라',9,red)
txt(15,124,'뒤쪽',10,teal,True)
txt(46,202,'ROBOTIS  ·  Waffle Pi Assembly VER2544, p.29   /   위치 안내용 축소도',8)
para(215,'기준점과 방향  /  단위 mm','상판 외곽의 돌출 귀를 제외한 256 × 256 사각형 중심이 원점입니다. 전방 +X, 로봇 왼쪽 +Y입니다.',
 '앞쪽 두 곳은 (+64, ±73), 뒤쪽 두 곳은 (−64, ±73)입니다. 각 모서리의 기존 나사는 그대로 둡니다.',
 '가까운 직선 가장자리에서 앞뒤로 64, 좌우로 55 들어온 위치입니다. 3개가 나란한 큰 원형 구멍의 가운데입니다.')
para(244,'위치 확인 근거','ROBOTIS Humble waffle_pi_base.stl에 작은 관통홀이 생략되어 있습니다. STL로 상판 면을 확인한 뒤',
 '공식 조립도에서 네 원을 맞춰 간격을 산출했습니다. 도면 축척 추정값은 128.000 × 146.001입니다.',
 '실물 제조 공차와 하부 배선은 반영되지 않았습니다. 전원을 끄고 00 지그로 먼저 확인하세요.')
txt(14,277,'출처   ROBOTIS 조립 설명서  |  Waffle Pi STL  |  LDS-02 사양     (각 항목 클릭)',8,teal)
for x,w,url in [(23,46,'https://www.robotis.com/service/download.php?no=750'),(70,30,'https://github.com/ROBOTIS-GIT/turtlebot3/blob/humble/turtlebot3_description/meshes/bases/waffle_pi_base.stl'),(101,33,'https://emanual.robotis.com/docs/en/platform/turtlebot3/appendix_lds_02/')]:
 p.insert_link(dict(kind=m.LINK_URI,uri=url,**{'from':m.Rect(x*u,272*u,(x+w)*u,279*u)}))
page(2,'실물 대조용 1:1 템플릿   /   A4')
txt(14,43,'실제 크기 100%로 인쇄하세요. 용지에 맞춤을 끄고 아래 100mm 눈금을 자로 확인하세요.',10,red,True)
rect(23,59,164,164,ink)
rect(81.6,117.6,46.8,46.8)
ln(23,141,187,141);ln(105,59,105,223)
for x in (41,169):
 for y in (68,214):
  circ(x,y,1.85,red);circ(x,y,6,line)
  ln(x-4,y,x+4,y,teal);ln(x,y-4,x,y+4,teal)
ln(41,54,169,54,teal);ln(41,52,41,56,teal);ln(169,52,169,56,teal)
txt(96,52,'128 mm',9,teal,True)
ln(18,68,18,214,teal);ln(16,68,20,68,teal);ln(16,214,20,214,teal)
txt(24,137,'146 mm',9,teal,True)
txt(89,134,'깔때기 접착 홈',9);txt(90,151,'46.8 × 46.8',9)
txt(158,137,'전방  →',10,red,True)
txt(83,99,'기둥 중심 간격 128 × 146',9)
txt(73,185,'Ø3.7 관통홀    /    기둥 양끝 Ø12',10,teal)
txt(14,235,'상판 외곽 164 × 164  ·  좌우 끝에서 9mm, 앞뒤 끝에서 18mm  ·  가운데는 장착 중심',9)
ln(55,250,155,250,ink,1)
for x in range(55,156,10):ln(x,250,x,246,ink,1)
txt(95,257,'100 mm',10,ink,True)
txt(14,272,'종이는 위치 확인용입니다. 실물 구멍이 맞지 않으면 조립을 중단하고 구멍을 임의로 넓히지 마세요.',9,red)
page(3,'출력과 조립 순서   /   A1 mini')
para(46,'01   지그부터 출력','00은 140 × 158 × 1.2의 확인용 테두리입니다. 긴 방향을 좌우로 놓고 네 곳에 M3가 동시에 통하는지',
 '확인합니다. 지그는 조립에서 빼세요. 순정 상판 아래에서 볼트와 와셔가 기판이나 케이블에 닿지 않아야 합니다.')
para(72,'02   기본안은 65mm 일체형 기둥 4개','01 기둥은 세워서 출력합니다. 지름 8, 양끝 지름 12, 내경 3.7입니다. 02 판은 홈을 위로 놓고 출력합니다.',
 '03 깔때기는 넓은 입구를 바닥에 둔 파일 그대로 출력합니다. 가장 큰 폭은 168이며 양쪽 여유는 각각 6입니다.',
 '각 파일은 별도 베드에서 100%로 출력합니다. 0.4 노즐, 0.2 레이어, 기둥 5벽 이상을 시작값으로 권합니다.',
 '기둥은 브림을 권합니다. 깔때기는 외부 브림 없이 슬라이서 배치와 첫 층 접착을 먼저 확인하세요.')
para(108,'03   전원을 끄고 볼트로 관통 체결','위에서 아래로 M3 볼트 머리 → 와셔 → 출력판 4 → 일체형 기둥 65 → 순정 상판 → 와셔 → 너트 순입니다.',
 'M3 × 85 볼트 4개, 평와셔 8개, 너트 4개가 후보입니다. 판 두께 9 가정 시 와셔 두 장과 너트를 포함해',
 '약 81.4mm입니다. 실제 체결부의 두께와 남는 나사 길이를 확인하세요. 기둥 안에 직접 탭을 내지 않습니다.',
 '기둥 끝을 찌그러뜨리지 않도록 대각선 순서로 조입니다. 아래쪽 간섭이 있으면 볼트 길이를 다시 선정하세요.')
para(144,'04   깔때기는 마지막에 부착','폭 46의 목을 판 중앙 46.8 사각 홈에 끼워 맞춘 후 소재에 맞는 접착제로 고정합니다. 홈 깊이는 1.2입니다.',
 '목 안쪽 40 × 40 바닥에는 접착제가 올라오지 않게 하세요. 완전 경화 후 모형 약으로 흔들림과 낙하를 시험하세요.',
 '입구 안쪽 164, 바깥 168, 높이 83입니다. 순정 상판부터 테두리까지 150.8mm이므로 팔의 투입 높이를 맞추세요.')
para(175,'05   센서와 주행 확인','순정 상판부터 LDS-02 최고점까지 직접 재세요. 받침대를 포함해 55mm 이하여야 설계 여유 10mm를 확보합니다.',
 '센서 자체 높이 42mm 외에 순정 받침과 배선도 포함합니다. 추가 하중에서 판 처짐과 회전부 간섭을 확인하세요.',
 '중심 기준 예상 기둥 방향은 ±48.8°, ±131.2°입니다. 장착 전후 /scan을 비교하고 저속으로 HOME을 시험하세요.',
 '최소 측정 거리는 160mm입니다. 정차 기준 180mm에서 여유가 작으므로 일괄 200mm 필터를 적용하지 마세요.')
para(211,'선택안   기존 20mm M3 스페이서를 사용할 때','01 기둥을 빼고 alternative의 45mm 연장관과 20mm 스페이서를 한 조씩 사용합니다. 금속 부품은 아래쪽에',
 '놓고 위쪽이 암나사일 때 판과 연장관을 M3 × 55로 고정합니다. 와셔 포함 유효 물림 약 5.5mm입니다.',
 '아래쪽 체결은 스페이서 성별과 실제 나사 깊이에 맞춥니다. 수나사 길이가 짧으면 기본안을 사용하세요.')
ln(14,243,196,243)
txt(14,254,'검증 범위',11,red,True)
txt(14,262,'STL의 닫힘, 치수와 관통홀 중심을 계산 검증했습니다. 실물 장착, 인쇄 수축, 하중 시험은 아직 진행하지 않았습니다.',9)
txt(14,270,'기준은 순정 Waffle Pi와 LDS-02입니다. 기존 36mm 출력 기둥과 구형 트레이 파일은 섞지 마세요.',9)
d.subset_fonts()
d.save('mounting.pdf',garbage=4,deflate=True)
