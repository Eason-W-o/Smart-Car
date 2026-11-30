/* Camera-group application extension. White road / dark surrounding ground.
 * Image-only element heuristics; validate against real camera frames on the course.
 */
#include "track.h"
#include "run_log.h"
#include <string.h>
#include <math.h>
#include <stdlib.h>

typedef struct { int l, r; } run_t;
static float road_width[CAR_IMAGE_H], previous_error;
static float speed_factor_smooth=1.0f;   /* 速度比例低通，避免误差抖动→油门忽高忽低 */
static uint32_t element_since;
static track_element_t active;
static int cross_count, hole_count;
static int obstacle_side;
static uint8_t lost_frames;
static uint8_t row_seen[CAR_IMAGE_H];
static float cross_latch;   /* 十字里锁存的偏差（进入十字瞬间），用来直行通过 */
static int ring_split_rows;   /* 本帧“白路被岛切成两段”的行数（诊断用） */
static int ring_left_lost, ring_right_lost;          /* 检测带内左右边线“丢线”行数 */
static int ring_ahead_rows, ring_ahead_drift;        /* 前方直行带内有效行数 / 中线漂移 */
static uint8_t ring_straight_ahead;                  /* 1=正前方有直行路段 */
static float edge_avg_l,edge_avg_r;                 /* 检测带内左右边线平均位置 */
static int   edge_rows_l,edge_rows_r;               /* 检测带内左右边线可见行数 */
static float edge_hist_l[CAR_RING_EDGE_HIST],edge_hist_r[CAR_RING_EDGE_HIST];
static uint8_t edge_hist_i,edge_hist_n;             /* 环形历史，用于判断“另一侧是否稳定” */

/* ---- 环岛（左右对称）---- */
#define RING_STAGE_IDLE     0
#define RING_STAGE_ENTER    1
#define RING_STAGE_INSIDE   2
static struct {
    int8_t  side;                       /* 0=无, -1=左环, +1=右环 */
    int8_t  stage;                      /* RING_STAGE_* */
    uint8_t votes, votes_strong, votes_med;
    uint8_t have_ref;
    uint8_t peak_valid;
    int8_t trust_side;                /* 补线时信哪条边：-1=信左线补右线，+1=信右线补左线 */
    float peak;                       /* ENTER 阶段信边线（左环=左线）弧度的峰值 */
    uint8_t ref_left[CAR_IMAGE_H], ref_right[CAR_IMAGE_H]; /* 0=该行无基准 */
    uint32_t stage_ms, ref_ms, cooldown_until;
} ring;

static float clampf(float x,float lo,float hi) { return x<lo?lo:(x>hi?hi:x); }
static int clampi(int x,int lo,int hi) { return x<lo?lo:(x>hi?hi:x); }

void track_reset(void)
{
    int y;
    for(y=0;y<CAR_IMAGE_H;y++)
        road_width[y]=CAR_WIDTH_FAR+(CAR_WIDTH_NEAR-CAR_WIDTH_FAR)*
            clampf((float)(y-CAR_SCAN_TOP)/(CAR_SCAN_BOTTOM-CAR_SCAN_TOP),0,1);
    previous_error=0; active=TRACK_NORMAL; element_since=0; lost_frames=0; speed_factor_smooth=1.0f;
    cross_latch=0.0f;
    cross_count=hole_count=0;
    obstacle_side=0;
    memset(row_seen,0,sizeof(row_seen));
    memset(&ring,0,sizeof(ring));
    edge_hist_n=0;edge_hist_i=0;edge_avg_l=edge_avg_r=0.0f;edge_rows_l=edge_rows_r=0;
}

static int threshold_image(uint8_t *im, int *contrast)
{
    uint32_t h[256]={0}, total=0, sum=0, wb=0, sb=0;
    float best=-1;
    int x,y,t,threshold=100,lo=0,hi=255;
    for(y=CAR_SCAN_TOP;y<=CAR_SCAN_BOTTOM;y++) for(x=0;x<CAR_IMAGE_W;x++) {
        uint8_t p=im[y*CAR_IMAGE_W+x]; h[p]++; total++; sum+=p;
    }
    /* 固定内部阈值：total/50 即裁掉灰度两端各约 2%，用于排除孤立反光/噪点。 */
    for(wb=0;lo<255;lo++){wb+=h[lo];if(wb>total/50)break;}
    for(wb=0;hi>0;hi--){wb+=h[hi];if(wb>total/50)break;}
    *contrast=hi-lo;wb=0;
    for(t=0;t<255;t++) {
        float d,score;
        wb+=h[t];sb+=h[t]*(uint32_t)t;
        if(!wb || wb==total) continue;
        d=(float)sb/wb-(float)(sum-sb)/(total-wb);
        score=(float)wb*(total-wb)*d*d;
        if(score>best){best=score;threshold=t;}
    }
    threshold=clampi(threshold+CAR_THRESHOLD_OFFSET,CAR_THRESHOLD_MIN,CAR_THRESHOLD_MAX);
    for(y=0;y<CAR_IMAGE_H;y++)for(x=0;x<CAR_IMAGE_W;x++)
        im[y*CAR_IMAGE_W+x]=im[y*CAR_IMAGE_W+x]>threshold?255:0;
    return threshold;
}

static int row_runs(const uint8_t *row,run_t *runs)
{
    int x=0,n=0;
    while(x<CAR_IMAGE_W){
        int l;
        while(x<CAR_IMAGE_W && !row[x])x++;
        l=x;
        while(x<CAR_IMAGE_W && row[x])x++;
        if(x-l>=CAR_MIN_WHITE_RUN && n<24){runs[n].l=l;runs[n].r=x-1;n++;}
    }
    return n;
}

static int zebra_rows(const uint8_t *im)
{
    int y,x,hits=0;
    /* 固定检测区：图像下方第 25..3 行、横向中央 60%，每隔 3 行采样。 */
    for(y=CAR_SCAN_BOTTOM-25;y<=CAR_SCAN_BOTTOM-3;y+=3){
        int transitions=0,previous=im[y*CAR_IMAGE_W+CAR_IMAGE_W/5]>0,stable=0;
        for(x=CAR_IMAGE_W/5+1;x<4*CAR_IMAGE_W/5;x++){
            int v=im[y*CAR_IMAGE_W+x]>0;
            if(v==previous)stable++;
            else {if(stable>=2)transitions++;previous=v;stable=0;} /* 连续同色至少 2 像素才计一次跳变 */
        }
        if(transitions>=CAR_ZEBRA_TRANSITIONS)hits++; /* 至少 3 个采样行命中才判斑马线 */
    }
    return hits>=3;
}

/* 记录"直道基准"左右边线：远近中线接近且居中时，把每行有界边线存下来。
 * 环岛口检测靠"一侧边线相对该基准外扩/内缩"来区分普通弯道。 */
static void ring_save_ref(const track_result_t *o,uint32_t now)
{
    int y,far_n=0,near_n=0,bounded=0;
    float far=0,near=0;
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
        ring.ref_left[y]=ring.ref_right[y]=0;
        if(!row_seen[y]||l<=1||r>=CAR_IMAGE_W-2)continue;
        w=r-l+1;
        if(w<(int)(road_width[y]*0.6f)||w>(int)(road_width[y]*1.5f))continue;
        ring.ref_left[y]=(uint8_t)l;ring.ref_right[y]=(uint8_t)r;
    }
    ring.have_ref=1;ring.ref_ms=now;
}

/* 单侧环岛口判据（左右对称）：一侧边线相对直道基准"开口"，同时对侧（外边界）仍贴合基准。
 * 这里不再要求"岛/缺口"同帧可见——实测环岛口先出现开口、岛边线往往晚几帧才进画面，
 * 旧版本的缺口要求会让投票永远到不了确认帧数（022~024 次就是因此一次都没触发）。 */
static uint8_t ring_ev_open[2], ring_ev_notch[2], ring_ev_opp[2], ring_ev_match[2], ring_ev_far[2], ring_ev_near[2];
#if CAR_RUN_LOG_ENABLE
static uint32_t ring_diag_at;
static uint8_t ring_diag_flip;
#endif
/* 环岛检测（按逐飞官方思路）：
 * 直线时左右边线都可见；接近环岛口时“一侧突然丢线，而另一侧位置几乎不变”。
 * 普通弯道一侧丢线时，另一侧会随车身转动明显移动，用“另一侧在最近若干帧内是否稳定”区分。 */
static int ring_evidence(void)
{
    int i;
    float l_old=0.0f,r_old=0.0f;
    if(edge_hist_n<CAR_RING_EDGE_HIST)return 0;
    for(i=0;i<CAR_RING_EDGE_HIST;i++){l_old+=edge_hist_l[i];r_old+=edge_hist_r[i];}
    l_old/=(float)CAR_RING_EDGE_HIST;r_old/=(float)CAR_RING_EDGE_HIST;
    /* 左丢右稳 -> 左环；右丢左稳 -> 右环 */
    if(edge_rows_l<=CAR_RING_EDGE_LOST_ROWS&&edge_rows_r>=CAR_RING_EDGE_MIN_ROWS&&
       fabsf(edge_avg_r-r_old)<=CAR_RING_EDGE_STABLE_PX)return -1;
    if(edge_rows_r<=CAR_RING_EDGE_LOST_ROWS&&edge_rows_l>=CAR_RING_EDGE_MIN_ROWS&&
       fabsf(edge_avg_l-l_old)<=CAR_RING_EDGE_STABLE_PX)return 1;
    return 0;
}

static void ring_edge_push(void)
{
    edge_hist_l[edge_hist_i]=edge_rows_l>0?edge_avg_l:0.0f;
    edge_hist_r[edge_hist_i]=edge_rows_r>0?edge_avg_r:0.0f;
    edge_hist_i=(uint8_t)((edge_hist_i+1u)%CAR_RING_EDGE_HIST);
    if(edge_hist_n<CAR_RING_EDGE_HIST)edge_hist_n++;
}

static void ring_update(const track_result_t *o,uint32_t now)
{
    int side;
    if(ring.side){
        if(ring.stage==RING_STAGE_INSIDE&&(uint32_t)(now-ring.stage_ms)>=CAR_RING_INSIDE_MAX_MS){
            ring.side=0;ring.stage=RING_STAGE_IDLE;
            ring.cooldown_until=now+CAR_RING_COOLDOWN_MS;
        }
        return;
    }
    if(now<ring.cooldown_until)return;
    if(o->zebra)return;
    side=ring_evidence();
    if(!side){ring.votes_med=0;return;}
    if(ring.votes_med<255)ring.votes_med++;
    if(ring.votes_med>=CAR_RING_MEDIUM_CONFIRM_FRAMES){
        ring.side=(int8_t)side;ring.stage=RING_STAGE_ENTER;ring.stage_ms=now;
        ring.votes_med=0;ring.peak_valid=0;ring.peak=0;ring.trust_side=(int8_t)side;
    }
}

/* 选择补线的“可信边”：比较前瞻窗口内左右边线的可见行数与逐行跳变，
 * 更连续（跳变小、行数多）的一侧作为可信边，另一侧按路宽补出来。 */
static void ring_pick_trust(const track_result_t *o)
{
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
    if(lvis<3)ring.trust_side=1;
    else if(rvis<3)ring.trust_side=-1;
    else if(ljump+2.0f<rjump)ring.trust_side=-1;   /* 左线更平滑 */
    else if(rjump+2.0f<ljump)ring.trust_side=1;    /* 右线更平滑 */
    else ring.trust_side=ring.side;                 /* 差不多时按入环方向：左环信左、右环信右 */
}

static int ring_guide(track_result_t *o,float *err)
{
    int y,wsum=0,rows=0;
    float sum=0;
    for(y=CAR_LOOKAHEAD_ROW-CAR_LOOKAHEAD_HALF_WINDOW;
        y<=CAR_LOOKAHEAD_ROW+CAR_LOOKAHEAD_HALF_WINDOW;y++){
        int wt,l=0,r=0,have_l,have_r;
        float w,center;
        if(!row_seen[y])continue;
        /* 逐行“直道实测路宽”（近大远小由这张逐行表体现：第 32 行≈88px，114 行≈176px），
         * 有直道基准就用基准实测值，没有基准用路宽模型。 */
        if(ring.ref_left[y]&&ring.ref_right[y])
            w=(float)(ring.ref_right[y]-ring.ref_left[y]+1);
        else
            w=road_width[y];
        have_l=(o->left[y]>1);
        have_r=(o->right[y]<CAR_IMAGE_W-2);
        if(!have_l&&!have_r)continue;
        l=have_l?o->left[y]:clampi((int)(o->right[y]-w),0,CAR_IMAGE_W-1);
        r=have_r?o->right[y]:clampi((int)(o->left[y]+w),0,CAR_IMAGE_W-1);
        /* 旧工程做法：两条边都在时直接取中点（不受宽度模型/畸变影响）；
         * 只有一条边时，用“可信边 ± 半路宽”再把结果夹回可见的 [l,r] 之间，避免补线跑到画面外。 */
        if(have_l&&have_r){
            center=((float)l+(float)r)*0.5f;
        }else if(ring.trust_side<0){
            center=clampf((float)l+w*0.5f,(float)l,(float)r);
        }else{
            center=clampf((float)r-w*0.5f,(float)l,(float)r);
        }
        l=clampi(l,0,CAR_IMAGE_W-1);r=clampi(r,0,CAR_IMAGE_W-1);
        center=clampf(center,0.0f,(float)(CAR_IMAGE_W-1));
        o->left[y]=(uint8_t)l;o->right[y]=(uint8_t)r;
        o->mid[y]=(uint8_t)clampi((int)(center+0.5f),0,CAR_IMAGE_W-1);
        wt=CAR_LOOKAHEAD_HALF_WINDOW+1-abs(y-CAR_LOOKAHEAD_ROW);
        if(wt<=0)continue;
        sum+=center*wt;wsum+=wt;rows++;
    }
    if(wsum<CAR_RING_GUIDE_MIN_WEIGHT||rows<3)return 0;
    *err=clampf(sum/(float)wsum-CAR_IMAGE_W*0.5f,-CAR_STEER_ERR_LIMIT_PX,CAR_STEER_ERR_LIMIT_PX);
    return 1;
}


/* ---- 环岛特征（显示/记录用，不参与控制） ----
 * 实拍标定：环岛中心黑色岛 = 背景之外、尺寸有界、至少两侧被白路包围的黑色块。
 * 在 1/2 降采样图(94x60)上做 4 连通域；阈值由 166~169 次记录离线标定：
 *   面积 75~900、宽 12~47、高 7~40、宽高比 0.6~2.6、四侧白邻接 >=2 侧。
 * 连续 2 帧命中才置标志。 */
static uint8_t ring_island_scan(const uint8_t *im)
{
    enum { RW=94, RH=60, MAXP=RW*RH };
    static uint8_t mask[MAXP];
    static int16_t stk[MAXP];
    static uint8_t hold=0;
    int x,y,found=0;
    for(y=0;y<RH;y++)for(x=0;x<RW;x++){
        const uint8_t *row=im+((y*2)*CAR_IMAGE_W);
        mask[y*RW+x]=(row[x*2]<=128)?1:0;
    }
    for(y=0;y<RH;y++){
        for(x=0;x<RW;x++){
            int a,x0,x1,y0,y1,top;
            if(mask[y*RW+x]!=1)continue;
            a=0;x0=x;x1=x;y0=y;y1=y;top=0;
            stk[top++]=(int16_t)(y*RW+x);mask[y*RW+x]=2;
            while(top>0){
                int q=stk[--top];int qy=q/RW,qx=q-qy*RW;
                a++;
                if(qx<x0)x0=qx;if(qx>x1)x1=qx;if(qy<y0)y0=qy;if(qy>y1)y1=qy;
                if(qx>0   && mask[q-1]==1){mask[q-1]=2;stk[top++]=(int16_t)(q-1);}
                if(qx<RW-1&& mask[q+1]==1){mask[q+1]=2;stk[top++]=(int16_t)(q+1);}
                if(qy>0   && mask[q-RW]==1){mask[q-RW]=2;stk[top++]=(int16_t)(q-RW);}
                if(qy<RH-1&& mask[q+RW]==1){mask[q+RW]=2;stk[top++]=(int16_t)(q+RW);}
            }
            if(found)continue;
            {
                int w=x1-x0+1,h=y1-y0+1,good=0,k,cnt,white;
                float asp;
                if(a<75||a>900)continue;
                if(w<12||w>47||h<7||h>40)continue;
                asp=(float)w/(float)h;
                if(asp<0.6f||asp>2.6f)continue;
                if(y0<5||y1>57)continue;
                if(x0>0){
                    cnt=0;white=0;
                    for(k=x0-2;k<x0;k++){int r;if(k<0)continue;for(r=y0;r<=y1;r++){cnt++;if(mask[r*RW+k]==0)white++;}}
                    if(cnt&&white*100/cnt>=50)good++;
                }
                if(x1<RW-1){
                    cnt=0;white=0;
                    for(k=x1+1;k<=x1+2&&k<RW;k++){int r;for(r=y0;r<=y1;r++){cnt++;if(mask[r*RW+k]==0)white++;}}
                    if(cnt&&white*100/cnt>=50)good++;
                }
                if(y0>0){
                    cnt=0;white=0;
                    for(k=y0-2;k<y0;k++){int c;if(k<0)continue;for(c=x0;c<=x1;c++){cnt++;if(mask[k*RW+c]==0)white++;}}
                    if(cnt&&white*100/cnt>=50)good++;
                }
                if(y1<RH-1){
                    cnt=0;white=0;
                    for(k=y1+1;k<=y1+2&&k<RH;k++){int c;for(c=x0;c<=x1;c++){cnt++;if(mask[k*RW+c]==0)white++;}}
                    if(cnt&&white*100/cnt>=50)good++;
                }
                if(good>=2)found=1;
            }
        }
    }
    if(found){if(hold<3)hold++;}else if(hold>0)hold--;
    return (uint8_t)(hold>=2);
}

void track_process(uint8_t *im,uint32_t now,track_result_t *o)
{
    int y,n,j,best,contrast,valid=0,weight_sum=0;
    int wide_both=0,open_l=0,open_r=0,split_rows=0,normal_rows=0;
    int split_vote=0;
    float center=CAR_IMAGE_W*0.5f,weighted=0;
    float curv_far=0,curv_near=0;
    int curv_far_n=0,curv_near_n=0;
    run_t runs[24];
    memset(o,0,sizeof(*o));
    memset(row_seen,0,sizeof(row_seen));
#if CAR_IMAGE_MIRROR_X
    for(y=0;y<CAR_IMAGE_H;y++)for(j=0;j<CAR_IMAGE_W/2;j++){
        uint8_t p=im[y*CAR_IMAGE_W+j];
        im[y*CAR_IMAGE_W+j]=im[y*CAR_IMAGE_W+CAR_IMAGE_W-1-j];
        im[y*CAR_IMAGE_W+CAR_IMAGE_W-1-j]=p;
    }
#endif
#if CAR_IMAGE_FLIP_Y
    for(y=0;y<CAR_IMAGE_H/2;y++)for(j=0;j<CAR_IMAGE_W;j++){
        uint8_t p=im[y*CAR_IMAGE_W+j];
        im[y*CAR_IMAGE_W+j]=im[(CAR_IMAGE_H-1-y)*CAR_IMAGE_W+j];
        im[(CAR_IMAGE_H-1-y)*CAR_IMAGE_W+j]=p;
    }
#endif
    o->threshold=(uint8_t)threshold_image(im,&contrast);
    o->zebra=(uint8_t)zebra_rows(im);
    for(y=0;y<CAR_IMAGE_H;y++){
        o->mid[y]=CAR_IMAGE_W/2;o->right[y]=CAR_IMAGE_W-1;
    }
    for(y=CAR_SCAN_BOTTOM;y>=CAR_SCAN_TOP;y--){
        float best_score=1e9f,candidate,chosen,expected=road_width[y];
        int l,r,width,bounded;
        n=row_runs(im+y*CAR_IMAGE_W,runs);best=-1;
        for(j=0;j<n;j++){
            float score;
            int width_px;
            l=runs[j].l;r=runs[j].r;width_px=r-l+1;
            /* 过窄白段多半是背景反光/边缘噪点：离中心较远时直接跳过，避免锁到错误白段 */
            if(width_px<expected*0.35f && fabsf((l+r)*0.5f-center)>expected*0.5f)continue;
            candidate=(l+r)*0.5f;
            if(l==0 && r<CAR_IMAGE_W-1)candidate=r-expected*0.5f;
            else if(r==CAR_IMAGE_W-1 && l>0)candidate=l+expected*0.5f;
            score=fabsf(candidate-center);
            if(center>=l && center<=r)score*=0.35f; /* 中心落在候选白色路面内时优先选该路段 */
            if(width_px<(int)(expected*0.55f))score+=expected*0.25f; /* 窄白段降权，优先整条赛道 */
            if(score<best_score){best_score=score;best=j;}
        }
        if(best<0){o->mid[y]=(uint8_t)clampi((int)center,0,CAR_IMAGE_W-1);continue;}
        l=runs[best].l;r=runs[best].r;width=r-l+1;bounded=l>1&&r<CAR_IMAGE_W-2;
        chosen=(l+r)*0.5f;
        if(l<=1 && r>=CAR_IMAGE_W-2){chosen=center;wide_both++;}
        else if(l<=1){chosen=r-expected*0.5f;open_l++;}
        else if(r>=CAR_IMAGE_W-2){chosen=l+expected*0.5f;open_r++;}
        else if(width>expected*1.65f){chosen=center;wide_both++;}
        else {
            normal_rows++;
            if(active==TRACK_NORMAL && n==1 && width>expected*0.65f && width<expected*1.4f)
                road_width[y]=0.98f*expected+0.02f*width; /* 路宽自适应：新测量占 2%，降低估计抖动 */
        }
        /* 分支投票忽略扫描区上下各 10 行；间隔阈值见下面 gap 判断。 */
        if(n>=2 && y>CAR_SCAN_TOP+10 && y<CAR_SCAN_BOTTOM-10){
            for(j=0;j<n-1;j++){
                int gap=runs[j+1].l-runs[j].r-1;
                if(gap>=5 && gap<expected*0.8f && /* 分支间隔至少 5 像素且小于估计路宽的 80% */
                   runs[j].r>center-expected*0.65f && runs[j+1].l<center+expected*0.65f){
                    split_rows++;
                    split_vote+=(runs[j].r-runs[j].l >= runs[j+1].r-runs[j+1].l)?-1:1;
                    break;
                }
            }
        }
        /* 连续性内部阈值：中心跳变超过估计路宽的 70% 就拒绝该行，避免误选远处亮斑。 */
        if(fabsf(chosen-center)>expected*0.7f && y<CAR_SCAN_BOTTOM-4)continue;
        chosen=clampf(chosen,1,CAR_IMAGE_W-2);
        o->left[y]=(uint8_t)l;o->right[y]=(uint8_t)r;o->mid[y]=(uint8_t)chosen;
        row_seen[y]=1;
        center=0.65f*chosen+0.35f*center;
        /* 弯道前馈：分别统计远端/近端中线，差值代表前方弯的曲率方向 */
        if(y>=CAR_CURV_FAR_TOP&&y<=CAR_CURV_FAR_BOTTOM){curv_far+=chosen;curv_far_n++;}
        else if(y>=CAR_CURV_NEAR_TOP&&y<=CAR_CURV_NEAR_BOTTOM){curv_near+=chosen;curv_near_n++;}
        if(width>=CAR_MIN_WHITE_RUN && !(l<=1&&r>=CAR_IMAGE_W-2)){
            if(y>=CAR_LOOKAHEAD_ROW-CAR_LOOKAHEAD_HALF_WINDOW &&
               y<=CAR_LOOKAHEAD_ROW+CAR_LOOKAHEAD_HALF_WINDOW){
                int w=CAR_LOOKAHEAD_HALF_WINDOW+1-abs(y-CAR_LOOKAHEAD_ROW);
                weighted+=chosen*w;weight_sum+=w;valid++;
            }
        }
        (void)bounded;
    }
    o->curvature=(curv_far_n&&curv_near_n)?
        (curv_far/(float)curv_far_n-curv_near/(float)curv_near_n):0.0f;
    /* 环岛检测：中段扫描带内左右边线的平均位置与可见行数（只看该带，避免近处白路占满画面） */
    {
        int y3;float sl=0.0f,sr=0.0f;int nl=0,nr=0;
        for(y3=CAR_RING_SCAN_TOP;y3<=CAR_RING_SCAN_BOTTOM;y3++){
            if(!row_seen[y3])continue;
            if(o->left[y3]>1){sl+=(float)o->left[y3];nl++;}
            if(o->right[y3]<CAR_IMAGE_W-2){sr+=(float)o->right[y3];nr++;}
        }
        edge_avg_l=nl?sl/(float)nl:0.0f;edge_avg_r=nr?sr/(float)nr:0.0f;
        edge_rows_l=nl;edge_rows_r=nr;
        ring_ev_open[0]=(uint8_t)clampi(nl,0,255);ring_ev_open[1]=(uint8_t)clampi(nr,0,255);
        ring_ev_notch[0]=(uint8_t)clampi(nr,0,255);ring_ev_notch[1]=(uint8_t)clampi(nl,0,255);
        ring_ev_opp[0]=ring_ev_opp[1]=(uint8_t)clampi((int)fabsf(edge_avg_r-edge_avg_l),0,255);
    }
    /* ---- 环岛/十字几何特征（用户实车经验）----
     * 单侧丢线 + 正前方直行 → 环岛口；单侧丢线 + 前方是弯的 → 普通弯道；两侧都丢 + 直行 → 十字。 */
    {
        int y2,bounded=0,minc=0,maxc=0,first=1;
        ring_left_lost=ring_right_lost=0;
        for(y2=CAR_RING_LOST_TOP;y2<=CAR_RING_LOST_BOTTOM;y2++){
            if(!row_seen[y2])continue;
            if(o->left[y2]<=1)ring_left_lost++;
            if(o->right[y2]>=CAR_IMAGE_W-2)ring_right_lost++;
        }
        for(y2=CAR_RING_AHEAD_TOP;y2<=CAR_RING_AHEAD_BOTTOM;y2++){
            int w2; float c2;
            if(!row_seen[y2])continue;
            if(o->left[y2]<=1||o->right[y2]>=CAR_IMAGE_W-2)continue;
            w2=o->right[y2]-o->left[y2]+1;
            if(w2<(int)(road_width[y2]*0.55f)||w2>(int)(road_width[y2]*1.5f))continue;
            c2=(o->left[y2]+o->right[y2])*0.5f;
            bounded++;
            if(first){minc=(int)c2;maxc=(int)c2;first=0;}
            else{if((int)c2<minc)minc=(int)c2;if((int)c2>maxc)maxc=(int)c2;}
        }
        ring_ahead_rows=bounded;
        ring_ahead_drift=bounded?(maxc-minc):255;
        ring_straight_ahead=(uint8_t)(bounded>=CAR_RING_AHEAD_MIN_ROWS&&ring_ahead_drift<=CAR_RING_AHEAD_STRAIGHT_PX);
    }
    o->ring_cand=CAR_RING_ENABLE?0:ring_island_scan(im);   /* 环岛特征仅显示，暂不参与控制 */
    /* ---- 元素识别 ---- */
    ring_split_rows=split_rows;
    cross_count=(CAR_CROSS_ENABLE && wide_both>=CAR_CROSS_WIDE_ROWS && split_rows<6)?cross_count+1:0; /* 十字：白路横贯整幅的行数 */
    hole_count=(CAR_OBSTACLE_ENABLE && split_rows>=5 && wide_both<10 && open_l<14 && open_r<14)?hole_count+1:0;
    if(!ring.side)ring_save_ref(o,now);
    if(CAR_RING_ENABLE){ring_update(o,now);ring_edge_push();}   /* 环岛状态机 + 边线历史（用于“另一侧是否稳定”判断） */
    if(ring.side<0)active=TRACK_RING_LEFT;    else if(ring.side>0)active=TRACK_RING_RIGHT;
    else{
        if(active==TRACK_RING_LEFT||active==TRACK_RING_RIGHT)active=TRACK_NORMAL;
        if(!o->zebra&&CAR_CROSS_ENABLE&&active==TRACK_NORMAL&&cross_count>=CAR_ELEMENT_CONFIRM_FRAMES){
            active=TRACK_CROSS;element_since=now;
            /* 进入十字瞬间锁存当前偏差，十字内按这个方向直行（旧工程做法） */
            cross_latch=clampf(previous_error,-CAR_CROSS_LATCH_MAX_PX,CAR_CROSS_LATCH_MAX_PX);
        }
        if(active==TRACK_CROSS&&(wide_both<CAR_CROSS_MIN_ROWS||(uint32_t)(now-element_since)>CAR_CROSS_MAX_MS))active=TRACK_NORMAL;
        if(CAR_OBSTACLE_ENABLE&&active==TRACK_NORMAL&&hole_count>=CAR_ELEMENT_CONFIRM_FRAMES){
            obstacle_side=CAR_OBSTACLE_SIDE?CAR_OBSTACLE_SIDE:(split_vote<=0?-1:1);
            active=obstacle_side<0?TRACK_OBSTACLE_LEFT:TRACK_OBSTACLE_RIGHT;element_since=now;
        }
        if(active==TRACK_OBSTACLE_LEFT||active==TRACK_OBSTACLE_RIGHT){
            if((uint32_t)(now-element_since)>CAR_OBSTACLE_HOLD_MS&&split_rows<3)active=TRACK_NORMAL;
            if((uint32_t)(now-element_since)>3000)active=TRACK_NORMAL;
        }
    }
#if CAR_RUN_LOG_ENABLE
    /* 环岛诊断包：每 200ms 交替上报左右两侧的开口/缺口计数，recorder 写 ring_diag.csv。
     * 调试门槛时可以直接看正常路段和环岛口的计数差多少。 */
    if((uint32_t)(now-ring_diag_at)>=200u){
        int idx;
        ring_diag_at=now;
        idx=ring.side<0?0:(ring.side>0?1:(ring_diag_flip=!ring_diag_flip));
        /* stage=9 表示“环岛特征命中”（仅显示/记录，不参与控制），便于跑完统计误报 */
        run_log_ring(now,o->ring_cand?9u:(uint8_t)ring.stage,o->ring_cand?1u:ring.votes,ring_ev_open[idx],ring_ev_notch[idx],ring_ev_opp[idx],ring_ev_match[idx],(uint8_t)idx,ring_ev_far[idx],(uint8_t)clampi(ring_split_rows,0,255));
    }
#endif
    o->valid=(uint8_t)(contrast>=CAR_MIN_CONTRAST && valid>=CAR_MIN_VALID_ROWS && weight_sum>0);
    if(o->valid){
        float err=weighted/weight_sum-CAR_IMAGE_W*0.5f;
        previous_error+=CAR_CENTER_FILTER*(err-previous_error);
        lost_frames=0;
    }else{
        /* 丢线/图像不可靠：先保持原打角若干帧（弯中短暂丢线不能突然松舵，否则拐大弯/冲出），
         * 超过保持帧数后再逐帧回零。 */
        if(lost_frames<CAR_LOST_HOLD_FRAMES)lost_frames++;
        else previous_error*=CAR_LOST_ERROR_DECAY;
    }
    /* 十字/斑马线上允许有限补线；普通道路行数至少 8 行才延续有效状态。 */
    if(!o->valid && contrast>=CAR_MIN_CONTRAST &&
       (o->zebra || (active==TRACK_CROSS && now-element_since<CAR_CROSS_MAX_MS)) && normal_rows>=8)
        o->valid=1;
    /* 斑马线（起/终点线）：条纹会切出多条白段，强制回正走直线通过 */
    if(o->zebra){
        previous_error*=0.35f;
        lost_frames=0;
        o->valid=1;
    }
    /* 十字：按进入瞬间锁存的偏差直行，并逐步回正（避免在宽白区乱选边线导致猛打舵） */
    if(active==TRACK_CROSS&&!o->zebra){
        previous_error=cross_latch;
        if(cross_latch>0.0f)
            cross_latch=clampf(cross_latch-CAR_CROSS_SLEW_PX,-CAR_CROSS_LATCH_MAX_PX,CAR_CROSS_LATCH_MAX_PX);
        else if(cross_latch<0.0f)
            cross_latch=clampf(cross_latch+CAR_CROSS_SLEW_PX,-CAR_CROSS_LATCH_MAX_PX,CAR_CROSS_LATCH_MAX_PX);
        lost_frames=0;
        o->valid=1;
    }
    /* 环岛控制（逐飞官方思路）：
     * ENTER：只丢一侧线、另一侧稳定 → 先“补丢线”保持直行（中线 = 稳定边 ± 半路宽），
     *        同时盯岛边缘（丢线侧重新出现后的位置）：先增大后减小，越过峰值说明到了岛最近点；
     * INSIDE：以岛边缘为可信边补出另一侧线取中线，沿岛边缘拐进环内；
     * 补线失败时用保守打角兜底。 */
    if(ring.side){
        float w=road_width[CAR_LOOKAHEAD_ROW];
        ring_pick_trust(o);
        if(ring.stage==RING_STAGE_ENTER){
            float mid=0.0f;int have=0;
            if(ring.side<0){ if(edge_rows_r>=CAR_RING_EDGE_MIN_ROWS){mid=edge_avg_r-w*0.5f;have=1;} }
            else{ if(edge_rows_l>=CAR_RING_EDGE_MIN_ROWS){mid=edge_avg_l+w*0.5f;have=1;} }
            if(have)previous_error=clampf(mid-CAR_IMAGE_W*0.5f,-CAR_STEER_ERR_LIMIT_PX,CAR_STEER_ERR_LIMIT_PX);
            else previous_error*=0.6f;
            lost_frames=0;o->valid=1;
            {
                int island_rows=(ring.side<0)?edge_rows_l:edge_rows_r;
                float island_avg=(ring.side<0)?edge_avg_l:edge_avg_r;
                if(island_rows>=CAR_RING_EDGE_MIN_ROWS){
                    if(!ring.peak_valid){ring.peak=island_avg;ring.peak_valid=1;}
                    else if(island_avg>ring.peak)ring.peak=island_avg;
                    else if((ring.peak-island_avg)>=CAR_RING_PEAK_FALL_PX&&
                            (uint32_t)(now-ring.stage_ms)>=CAR_RING_ENTER_MIN_MS){
                        ring.stage=RING_STAGE_INSIDE;ring.stage_ms=now;ring.peak_valid=0;
                    }
                }
            }
            if(ring.stage==RING_STAGE_ENTER&&(uint32_t)(now-ring.stage_ms)>=CAR_RING_ENTER_MAX_MS){
                ring.stage=RING_STAGE_INSIDE;ring.stage_ms=now;ring.peak_valid=0;
            }
        }
        if(ring.stage==RING_STAGE_INSIDE){
            float gerr;
            ring.trust_side=ring.side;   /* 以岛边缘为可信边：左环信左线补右线，右环反之 */
            if(ring_guide(o,&gerr)){previous_error=gerr;lost_frames=0;o->valid=1;}
            else{
                uint32_t el=(uint32_t)(now-ring.stage_ms);
                if(el<CAR_RING_INSIDE_BIAS_MS){
                    float k=1.0f-(float)el/(float)CAR_RING_INSIDE_BIAS_MS;
                    previous_error=ring.side*CAR_RING_INSIDE_BIAS_PX*k;
                    lost_frames=0;o->valid=1;
                }
            }
        }
    }
    o->error=previous_error;
    o->confidence=(uint8_t)clampi(valid*100/(2*CAR_LOOKAHEAD_HALF_WINDOW+1),0,100);
    o->element=!o->valid?TRACK_LOST:(o->zebra?TRACK_ZEBRA:active);
    /* 弯道降速：误差 0→CAR_SPEED_TURN_RANGE_PX 之间从 1.0 降到 CAR_SPEED_TURN_FACTOR，
     * 误差到 110px 才降到最低，避免稍有一点偏差就大幅减速（之前 80px 太低导致弯道过慢）。 */
    {
        float sf=clampf(1.0f-fabsf(o->error)/CAR_SPEED_TURN_RANGE_PX,CAR_SPEED_TURN_FACTOR,1.0f);
        if(o->zebra)sf=CAR_SPEED_ZEBRA_FACTOR;
        else if(active==TRACK_CROSS)sf=CAR_SPEED_CROSS_FACTOR;
        else if(active!=TRACK_NORMAL)sf=CAR_SPEED_SPECIAL_FACTOR;
        speed_factor_smooth+=CAR_SPEED_FACTOR_FILTER*(sf-speed_factor_smooth);
        o->speed_factor=speed_factor_smooth;
    }
}
