// Approved clock-authoring geometry. Ordered points are not valve positions.
#include "pc_ui.h"
#include "ui_ids.h"
#include "ui_numfmt.h"
#include "ui_util.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
namespace pc {
using namespace ui;
static int travelFor(int start,int end,int dir){int extra=(dir*(end-start))%12;if(extra<0)extra+=12;return 360+30*extra;}
static void clockXY(const ProgramMeta& m,int index,int* x,int* y){
 int hour=knotHour(m.start_hour,m.dir,index);float a=hour*3.14159265359f/6;int radius=index<12?46:60;
 *x=88+(int)lroundf(radius*sinf(a));*y=118-(int)lroundf(radius*cosf(a));
}
void Ui::drawSlider(Widget& w){
 Rect r=w.r;const int cy=r.y+14;fillR(rcMake(r.x,r.y+4,r.w,18),C_BG);int val=w.val<0?0:w.val>1000?1000:w.val;int at=8+(r.w-16)*val/1000;
 fillR(rcMake(r.x+8,cy-1,r.w-16,3),C_LINE);fillR(rcMake(r.x+8,cy-1,at-8,3),C_TEAL);
 for(int dy=-7;dy<=7;++dy){int dx=(int)sqrtf((float)(49-dy*dy));fillR(rcMake(r.x+at-dx,cy+dy,2*dx+1,1),C_TEAL);if(abs(dy)<=5){int inner=(int)sqrtf((float)(25-dy*dy));fillR(rcMake(r.x+at-inner,cy+dy,2*inner+1,1),C_BG);}}
}
void Ui::dragValue(int x){
 if(screen_==SC_INTERP&&running()){toastStr(S_LOCK_TOAST);consumePress();return;}
 if(t_layer_!=0||t_idx_<0)return;
 Widget& w=W(0,t_idx_);if(w.kind!=K_SLIDER)return;
 float f=safeClamp((x-w.r.x-8)/(float)(w.r.w-16),0,1);
 if(screen_==SC_MANUAL){manual_target_=floorf(f*be_.settings().target_max_mmh2o*10+0.5f)/10;be_.setTarget(manual_target_);}
 else if(screen_==SC_INTERP){ProgramData* p=be_.editProgramChecked(form_pub_);if(!p){consumePress();rebuildScreen();return;}p->meta.smooth_pct=floorf(f*100+0.5f);be_.markEdited();const bool ok=be_.rebuildProgram();const ProgramData* view=be_.programViewAt(&form_pub_);if(ok)graphLoadProgram(view,true);}   // R22J176: the slider edits the program it shows
 force_=true;
}
void Ui::buildSetup(){
 addHeader(S_SETUP_TITLE,true);
 int i=addW(0,K_LABEL,70,40,32,268,18,ST_LABEL2,F_LEFT);setPtr(0,i,"시작과 종료 지점 설정",FONT_12);
 static const int ids[5]={ST_START,ST_DIR,ST_END,ST_DURATION,ST_DELAY};
 static const int label[5]={S_F_START_HOUR,S_F_DIR,S_SETUP_END,S_F_DURATION,S_F_DELAY};
 for(int j=0;j<5;++j){if(j==1){i=addW(0,K_LABEL,ST_DIR,164,54,144,14,ST_LABEL2,F_LEFT);setStr(0,i,label[j]);W(0,i).font=FONT_12;continue;}
  i=addW(0,j==4?K_ROW:K_FIELD,(uint8_t)ids[j],12+(j%2)*152,54+(j/2)*46,j==4?296:144,j==4?38:44,j==4?ST_FLAT_ROW:ST_FORM_FIELD,0);setStr(0,i,label[j]);setDyn2(0,i,"",FONT_16B,32);}
 i=addW(0,K_BUTTON,90,164,68,70,32,ST_SEGMENT,0);setStr(0,i,S_V_CW);W(0,i).font=FONT_14;
 i=addW(0,K_BUTTON,91,238,68,70,32,ST_SEGMENT,0);setStr(0,i,S_V_CCW);W(0,i).font=FONT_14;
 i=addW(0,K_BUTTON,ST_POINTS,148,kFooterY,164,kBtnH,ST_PRIMARY,0);setStr(0,i,S_SETUP_POINTS);
 i=addW(0,K_BUTTON,ID_BACK+20,12,kFooterY,128,kBtnH,ST_OUTLINE,0);setStr(0,i,S_CANCEL);
}
void Ui::updateSetup(const Snapshot&){
 for(int j=0;j<5;++j){char b[36];if(j==0||j==2)ufmt(b,sizeof(b),"%d시",j==0?setup_start_:setup_end_);
 else if(j==1){setFlag(0,findWidget(0,90),F_ON,setup_dir_>0);setFlag(0,findWidget(0,91),F_ON,setup_dir_<0);continue;}
 else {char value[24];fmtFixed(value,sizeof(value),(j==3?setup_duration_:setup_delay_)/10.0f,1);ufmt(b,sizeof(b),"%s초",value);}
 int i=findWidget(0,ST_START+j);setDyn2(0,i,b,j==1?FONT_12:FONT_16B,32);if(j==1)W(0,i).val=setup_dir_;
 }
}
void Ui::actSetup(int id){
 if(id==90||id==91){if(!running())setup_dir_=id==90?1:-1;return;}
 if(id==ID_BACK||id==ID_BACK+20){goBack();return;}
 if(id>=ST_START&&id<=ST_DELAY){openEdit(id-ST_START);return;}
 if(id!=ST_POINTS)return;
 if(running()){setup_confirmed_=false;toastStr(S_LOCK_TOAST);return;}
 if(be_.programDirty()&&!setup_confirmed_){openConfirm(CA_DISCARD_SETUP,S_CF_DISCARD_TITLE,nullptr,S_CF_DISCARD_MSG,S_DISCARD,S_CF_KEEP);return;}
 setup_confirmed_=false;
 be_.discardProgram();ProgramData* p=be_.editProgram();if(!p){toastStr(S_SR_BUSY);return;}
 ProgramMeta& m=p->meta;m.source=1;m.start_hour=(uint8_t)setup_start_;m.dir=(int8_t)setup_dir_;m.travel_deg=(uint16_t)travelFor(setup_start_,setup_end_,setup_dir_);m.knot_count=(uint8_t)knotCountForTravel(m.travel_deg);
 m.duration_ds=setup_duration_;m.delay_ds=setup_delay_;m.smooth_pct=0;strncpy(m.name,new_name_,kNameMax);m.name[kNameMax]=0;
 for(int j=0;j<kMaxKnots;++j)m.knots[j]=j<m.knot_count?fminf(100,be_.settings().target_max_mmh2o):0;
 if(!be_.rebuildProgram()){toastStr(S_T_PREVIEW_FAIL);return;}
 clock_point_=0;gotoScreen(SC_KNOT,true);
}
void Ui::drawClock(Widget& w){
 const ProgramData* p=be_.program();if(!p)return;const Rect r=w.r;
 int px[24],py[24];for(int j=0;j<p->meta.knot_count&&j<24;++j)clockXY(p->meta,j,px+j,py+j);
 int rows=kBandPx/r.w;
 for(int y0=0;y0<r.h;y0+=rows){int h=r.h-y0<rows?r.h-y0:rows;
  for(int y=0;y<h;++y)for(int x=0;x<r.w;++x){int gx=r.x+x,gy=r.y+y0+y,dx=gx-88,dy=gy-118,rr=dx*dx+dy*dy;uint16_t color=C_BG;
   if(abs(rr-2116)<50||abs(rr-3600)<65)color=C_LINE;
   for(int j=0;j<p->meta.knot_count&&j<24;++j){int ex=gx-px[j],ey=gy-py[j],d=ex*ex+ey*ey;int radius=j==clock_point_?6:4;if(d<=radius*radius)color=j==clock_point_?(d>=16?C_TEAL:C_TEAL_DK):(d>=9?C_TEAL:C_BG);}
   if(clock_point_>=0&&clock_point_<p->meta.knot_count){
    int vx=px[clock_point_]-88,vy=py[clock_point_]-118;
    if(((rr>100&&rr<500)||(rr>1521&&rr<vx*vx+vy*vy-200))&&abs(dx*vy-dy*vx)<50&&dx*vx+dy*vy>0)color=C_TEAL;
   }
   // Direction cue outside the tracks, never a second numeral set.
   int ax=gx-133,ay=gy-78,arc=ax*ax+ay*ay;if(gy<=78&&arc>=169&&arc<=196)color=C_TEAL;
   int tip=p->meta.dir>0?147:119;if(gy>=75&&gy<=80&&abs(gx-tip)==80-gy)color=C_TEAL;
   if(rr<=9)color=C_TEAL;
   band_[y*r.w+x]=color;
  }blitR(r.x,r.y+y0,r.w,h,band_);
 }
}
void Ui::buildClock(){
 addHeader(S_CLOCK_TITLE,true);const ProgramData* p=be_.program();if(!p)return;
 if(clock_point_>=p->meta.knot_count)clock_point_=p->meta.knot_count-1;
 if(clock_point_<0)clock_point_=0;
 int i=addW(0,K_LABEL,CK_NAME,8,32,184,20,ST_LABEL2,F_LEFT);char name[40];fitInto(name,sizeof(name),p->meta.name,FONT_14,184);setDyn(0,i,name,FONT_14,40);
 i=addW(0,K_LABEL,108,200,32,112,20,ST_LABEL2,F_RIGHT);char meta[40],duration[16];fmtDs(duration,sizeof(duration),p->meta.duration_ds);ufmt(meta,sizeof(meta),"%d점 · %s초",p->meta.knot_count,duration);setDyn(0,i,meta,FONT_12,40);
 i=addW(0,K_CLOCK,CK_RING,8,52,160,134,ST_LABEL,0);
 // One inner numeral set, below both ordered visit tracks.
 for(int hour=1;hour<=12;++hour){float a=hour*3.14159265359f/6;int x=88+(int)lroundf(32*sinf(a)),y=118-(int)lroundf(32*cosf(a));char b[4];ufmt(b,sizeof(b),"%d",hour);
  i=addW(0,K_LABEL,(uint8_t)(80+hour),x-7,y-6,14,12,ST_LABEL2,0);setDyn(0,i,b,FONT_12,4);}
 i=addW(0,K_LABEL,CK_POS,176,54,136,24,ST_HOME_OK,F_LEFT);setDyn(0,i,"",FONT_16B,40);
 i=addW(0,K_LABEL,CK_INFO,176,80,136,18,ST_LABEL2,F_LEFT);setDyn(0,i,"",FONT_14,32);
 i=addW(0,K_FIELD,CK_VALUE,176,102,136,44,ST_OPEN_FIELD,0);setStr(0,i,S_CLOCK_PRESS);setDyn2(0,i,"",FONT_20B,24);
 i=addW(0,K_LABEL,110,252,122,60,18,ST_LABEL2,F_LEFT);setStr(0,i,S_UNIT_CMH2O12);
 i=addW(0,K_LABEL,CK_TIME,176,148,136,18,ST_LABEL2,F_LEFT);setDyn(0,i,"",FONT_14,36);
 i=addW(0,K_LABEL,CK_EXTRA,176,168,136,14,ST_LABEL2,F_LEFT);setDyn(0,i,"",FONT_12,64);
 static const int ids[3]={CK_PREV,CK_NEXT,CK_INTERP},strs[3]={S_CLOCK_PREV,S_CLOCK_NEXT,S_CLOCK_INTERP};
 for(int k=0;k<3;++k){i=addW(0,K_BUTTON,(uint8_t)ids[k],8+104*k,kFooterY,96,kBtnH,k==2?ST_PRIMARY:ST_BTN,0);setStr(0,i,strs[k]);}
}
void Ui::updateClock(const Snapshot&){
 const ProgramData* p=be_.program();if(!p)return;char b[72],v[16];const ProgramMeta& m=p->meta;
 ufmt(b,sizeof(b),kStrText[S_CLOCK_POS],clock_point_/12+1,knotHour(m.start_hour,m.dir,clock_point_));setDyn(0,findWidget(0,CK_POS),b,FONT_16B,40);
 ufmt(b,sizeof(b),kStrText[S_CLOCK_INFO],clock_point_+1,m.knot_count);setDyn(0,findWidget(0,CK_INFO),b,FONT_14,32);
 fmtCm(b,sizeof(b),m.knots[clock_point_],0);setDyn2(0,findWidget(0,CK_VALUE),b,FONT_20B,24);
 fmtFixed(v,sizeof(v),(float)m.duration_ds*clock_point_/((m.knot_count-1)*10),1);ufmt(b,sizeof(b),kStrText[S_CLOCK_TIME],v);setDyn(0,findWidget(0,CK_TIME),b,FONT_14,36);
 ufmt(b,sizeof(b),"%d / %d deg",clock_point_*30,m.travel_deg);setDyn(0,findWidget(0,CK_EXTRA),b,FONT_12,64);
 setFlag(0,findWidget(0,CK_PREV),F_DISABLED,clock_point_==0);setFlag(0,findWidget(0,CK_NEXT),F_DISABLED,clock_point_+1>=m.knot_count);
 int i=findWidget(0,CK_RING);W(0,i).val=(int16_t)clock_point_;
}
void Ui::actClock(int id){
 const ProgramData* p=be_.program();if(!p)return;
 if(id==ID_BACK){if(be_.programDirty())openConfirm(CA_DISCARD_BACK,S_CF_DISCARD_TITLE,nullptr,S_CF_DISCARD_MSG,S_DISCARD,S_CF_KEEP);else goBack();return;}
 if(id==CK_PREV&&clock_point_>0)--clock_point_;
 else if(id==CK_NEXT&&clock_point_+1<p->meta.knot_count)++clock_point_;
 else if(id==CK_VALUE){if(!openEdit(6+clock_point_))return;keypad_direct_=true;openKeypad();}   // R22J176: no keypad on a refused capture
 else if(id==CK_INTERP){gotoScreen(SC_INTERP,true);return;}
 else if(id==CK_RING){int best=-1,dist=100;for(int j=0;j<p->meta.knot_count;++j){int x,y;clockXY(p->meta,j,&x,&y);int dx=x-t_x_,dy=y-t_y_,d=dx*dx+dy*dy;if(d<dist){best=j;dist=d;}}if(best>=0)clock_point_=best;}
 int i=findWidget(0,CK_RING);W(0,i).sig=0;
}
void Ui::buildInterp(){
 form_pub_=be_.programPublication();addHeader(S_INTERP_TITLE,true);const ProgramData* p=be_.program();int i=addW(0,K_LABEL,CK_NAME,8,32,184,18,ST_LABEL2,F_LEFT);char name[40];fitInto(name,sizeof(name),p?p->meta.name:"",FONT_14,184);setDyn(0,i,name,FONT_14,40);
 i=addW(0,K_LABEL,108,200,32,112,18,ST_LABEL2,F_RIGHT);char meta[40],duration[16];fmtDs(duration,sizeof(duration),p?p->meta.duration_ds:0);ufmt(meta,sizeof(meta),"%d점 · %s초",p?p->count:0,duration);setDyn(0,i,meta,FONT_12,40);
 i=addW(0,K_LABEL,IP_PERCENT+40,8,50,200,14,ST_LABEL2,F_LEFT);setStr(0,i,S_PLOT_CURVE);W(0,i).style=ST_HOME_OK;W(0,i).font=FONT_12;
 i=addW(0,K_LABEL,IP_PERCENT+42,8,64,26,16,ST_LABEL2,F_RIGHT);setDyn(0,i,"",FONT_12,40);
 i=addW(0,K_GRAPH,FM_GRAPH,36,64,272,64,ST_GRAPH,0);graphInit(0,i,G_STATIC);graphLoadProgram(p,true);
 i=addW(0,K_LABEL,IP_PERCENT+41,8,128,304,14,ST_LABEL2,F_RIGHT);setDyn(0,i,"",FONT_12,40);
 i=addW(0,K_LABEL,IP_PERCENT,8,142,208,16,ST_LABEL2,F_LEFT);setDyn(0,i,"",FONT_14,64);
 i=addW(0,K_LABEL,IP_PERCENT+45,224,142,88,16,ST_LABEL,F_RIGHT);setDyn(0,i,"",FONT_16B,12);
 i=addW(0,K_SLIDER,IP_SLIDER,16,158,288,32,ST_BAR,0);
 i=addW(0,K_LABEL,IP_PERCENT+43,16,180,96,16,ST_LABEL2,F_LEFT);setPtr(0,i,"선형",FONT_12);
 i=addW(0,K_LABEL,IP_PERCENT+44,208,180,96,16,ST_LABEL2,F_RIGHT);setPtr(0,i,"부드럽게",FONT_12);
 i=addW(0,K_BUTTON,IP_POINTS,8,kFooterY,148,kBtnH,ST_OUTLINE,0);setStr(0,i,S_INTERP_POINTS);
 i=addW(0,K_BUTTON,IP_SAVE,164,kFooterY,148,kBtnH,ST_PRIMARY,0);setStr(0,i,S_SAVE);
}
void Ui::updateInterp(const Snapshot&){if(be_.programPublication()!=form_pub_){consumePress();if(modal_!=M_NONE){modal_=M_NONE;closeLayer(1);}keypad_direct_=false;rebuildScreen();return;}const ProgramData* p=be_.program();if(!p)return;char b[64];char time[20];fmtFixed(time,sizeof(time),g_.ymax4/4.0f,0);setDyn(0,findWidget(0,IP_PERCENT+42),time,FONT_12,40);fmtDs(time,sizeof(time),p->meta.duration_ds);ufmt(b,sizeof(b),kStrText[S_PLOT_TIME],time);setDyn(0,findWidget(0,IP_PERCENT+41),b,FONT_12,40);setDyn(0,findWidget(0,IP_PERCENT),kStrText[S_INTERP_STRENGTH],FONT_14,64);ufmt(b,sizeof(b),"%d%%",(int)p->meta.smooth_pct);setDyn(0,findWidget(0,IP_PERCENT+45),b,FONT_16B,12);W(0,findWidget(0,IP_SLIDER)).val=(int16_t)(p->meta.smooth_pct*10);setLock(0,findWidget(0,IP_SLIDER),running());setLock(0,findWidget(0,IP_SAVE),running());}
void Ui::actInterp(int id){if(id==ID_BACK||id==IP_POINTS){goBack();}else if(id==IP_SAVE)openSave();}
}
