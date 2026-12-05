#include "ring_repair.h"
#include <string.h>
#include <math.h>
#include <stdlib.h>

#ifndef CAR_RING_REPAIR_ALGO
#define CAR_RING_REPAIR_ALGO 0
#endif

static float rr_clampf(float x,float lo,float hi){return x<lo?lo:(x>hi?hi:x);}
static int   rr_clampi(int x,int lo,int hi){return x<lo?lo:(x>hi?hi:x);}

#if CAR_RING_REPAIR_ALGO == 0
/* ================= 现有算法（原 ring_guide / ring_save_ref / ring_pick_trust） ================= */
static uint8_t rr_ref_left[CAR_IMAGE_H],rr_ref_right[CAR_IMAGE_H];

void ring_repair_reset(void)
{
    memset(rr_ref_left,0,sizeof(rr_ref_left));
    memset(rr_ref_right,0,sizeof(rr_ref_right));
}

/* 记录“直道基准”左右边线：远近中线接近且居中时，把每行有界边线存下来。 */
void ring_repair_save_ref(const track_result_t *o,const uint8_t *row_seen,
                          const float *road_width,uint32_t now_ms)
{
    int y,far_n=0,near_n=0,bounded=0;
    float far=0,near=0;
    (void)now_ms;
    for(y=CAR_SCAN_TOP;y<=CAR_SCAN_BOTTOM;y++){
        int l=o->left[y],r=o->right[y],w;
        if(!row_seen[y]||l<=1||r>=CAR_IMAGE_W-2)continue;
        w=r-l+1;
        if(w<(int)(road_width[y]*0.6f)||w>(int)(road_width[y]*1.5f))continue;
        bounded++;
        if(y<CAR_LOOKAHEAD_ROW-6){far+=(l+r)*0.5f;far_n++;}
        else if(y>CAR_LOOKAHEAD_ROW+6){near+=(l+r)*0.5f;near_n++;}
    }
    if(bounded<CAR_RING_REF_MIN_ROWS||far_n<3||near_n<3)return;
    far/=far_n;near/=near_n;
    if(fabsf(far-near)>CAR_RING_STRAIGHT_DRIFT_PX)return;
    if(fabsf(near-CAR_IMAGE_W*0.5f)>CAR_RING_STRAIGHT_OFFSET_PX)return;
    for(y=CAR_SCAN_TOP;y<=CAR_SCAN_BOTTOM;y++){
        int l=o->left[y],r=o->right[y],w;
        rr_ref_left[y]=rr_ref_right[y]=0;
        if(!row_seen[y]||l<=1||r>=CAR_IMAGE_W-2)continue;
        w=r-l+1;
        if(w<(int)(road_width[y]*0.6f)||w>(int)(road_width[y]*1.5f))continue;
        rr_ref_left[y]=(uint8_t)l;rr_ref_right[y]=(uint8_t)r;
    }
}

int ring_repair_pick_trust(const ring_repair_in_t *in)
{
    const track_result_t *o=in->o;
    const uint8_t *row_seen=in->row_seen;
    int y,lvis=0,rvis=0,lprev=-1,rprev=-1;
    float ljump=0,rjump=0;
    for(y=CAR_LOOKAHEAD_ROW-CAR_LOOKAHEAD_HALF_WINDOW;
        y<=CAR_LOOKAHEAD_ROW+CAR_LOOKAHEAD_HALF_WINDOW;y++){
        if(!row_seen[y])continue;
        if(o->left[y]>1){
            lvis++;
            if(lprev>=0)ljump+=(float)abs((int)o->left[y]-lprev);
            lprev=o->left[y];
        }else lprev=-1;
        if(o->right[y]<CAR_IMAGE_W-2){
            rvis++;
            if(rprev>=0)rjump+=(float)abs((int)o->right[y]-rprev);
            rprev=o->right[y];
        }else rprev=-1;
    }
    if(lvis<3)return 1;
    if(rvis<3)return -1;
    if(ljump+2.0f<rjump)return -1;
    if(rjump+2.0f<ljump)return 1;
    return in->ring_side;
}

int ring_repair_run(const ring_repair_in_t *in,ring_repair_out_t *out)
{
    track_result_t *o=in->o;
    const uint8_t *row_seen=in->row_seen;
    const float *road_width=in->road_width;
    int y,wsum=0,rows=0;
    float sum=0;
    out->error=0.0f;out->ok=0;
    for(y=CAR_LOOKAHEAD_ROW-CAR_LOOKAHEAD_HALF_WINDOW;
        y<=CAR_LOOKAHEAD_ROW+CAR_LOOKAHEAD_HALF_WINDOW;y++){
        int wt,l=0,r=0,have_l,have_r;
        float w,center;
        if(!row_seen[y])continue;
        if(rr_ref_left[y]&&rr_ref_right[y]) w=(float)(rr_ref_right[y]-rr_ref_left[y]+1);
        else w=road_width[y];
        have_l=(o->left[y]>1);
        have_r=(o->right[y]<CAR_IMAGE_W-2);
        if(!have_l&&!have_r)continue;
        l=have_l?o->left[y]:rr_clampi((int)(o->right[y]-w),0,CAR_IMAGE_W-1);
        r=have_r?o->right[y]:rr_clampi((int)(o->left[y]+w),0,CAR_IMAGE_W-1);
        if(have_l&&have_r) center=((float)l+(float)r)*0.5f;
        else if(in->trust_side<0) center=rr_clampf((float)l+w*0.5f,(float)l,(float)r);
        else center=rr_clampf((float)r-w*0.5f,(float)l,(float)r);
        l=rr_clampi(l,0,CAR_IMAGE_W-1);r=rr_clampi(r,0,CAR_IMAGE_W-1);
        center=rr_clampf(center,0.0f,(float)(CAR_IMAGE_W-1));
        o->left[y]=(uint8_t)l;o->right[y]=(uint8_t)r;
        o->mid[y]=(uint8_t)rr_clampi((int)(center+0.5f),0,CAR_IMAGE_W-1);
        wt=CAR_LOOKAHEAD_HALF_WINDOW+1-abs(y-CAR_LOOKAHEAD_ROW);
        if(wt<=0)continue;
        sum+=center*wt;wsum+=wt;rows++;
    }
    if(wsum<CAR_RING_GUIDE_MIN_WEIGHT||rows<3)return 0;
    out->error=rr_clampf(sum/(float)wsum-CAR_IMAGE_W*0.5f,-CAR_STEER_ERR_LIMIT_PX,CAR_STEER_ERR_LIMIT_PX);
    out->ok=1;
    return 1;
}

#elif CAR_RING_REPAIR_ALGO == 1
/* ================= 新算法占位：在这里实现，返回 out->error（未加偏置） ================= */
void ring_repair_reset(void){}
void ring_repair_save_ref(const track_result_t *o,const uint8_t *row_seen,
                          const float *road_width,uint32_t now_ms){(void)o;(void)row_seen;(void)road_width;(void)now_ms;}
int ring_repair_pick_trust(const ring_repair_in_t *in){return in->ring_side;}
int ring_repair_run(const ring_repair_in_t *in,ring_repair_out_t *out)
{
    (void)in;
    out->error=0.0f;out->ok=0;
    return 0;
}
#endif
