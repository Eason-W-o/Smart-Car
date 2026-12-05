/* Camera-group application extension. White road / dark surrounding ground.
 * Image-only element heuristics; validate against real camera frames on the course.
 */
#include "track.h"
#include "ring_repair.h"
#include "car_control.h"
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

/* ---- P0-a 入环观测（2026-12-04）：只计算/记录，不参与任何控制判断 ---- */
static uint16_t ring_isl_area;                       /* 闭合岛面积（94x60 下采样像素） */
static uint8_t  ring_isl_cx,ring_isl_cy,ring_isl_growing;
static uint16_t ring_isl_hist[CAR_RING_ISLAND_HIST]; /* 岛面积历史（[0]=最新） */
#if CAR_RING_MOUTH_LOG_ONLY
static uint8_t  ring_mouth_vhole,ring_mouth_tops,ring_mouth_topsep;
static uint8_t  ring_mouth_ok,ring_mouth_flags;
#endif

/* ---- P0-a2 入环几何观测（只记录，不参与控制）---- */
static int8_t   geo_side,geo_side_major;
static uint8_t  geo_flags,geo_ll,geo_rr,geo_notch,geo_corner,geo_corner_row4;
static uint8_t  geo_corner_recent,geo_fork_recent,geo_corner2_recent;
static uint8_t  ring_vote_hist[CAR_RING_VOTE_WINDOW],ring_vote_n;
static int8_t   geo_side_hist[CAR_RING_GEOM_SIDE_HIST];
static uint8_t  geo_side_i,geo_corner_hist[CAR_RING_GEOM_CONFIRM_FRAMES],geo_corner_i;
static uint8_t  geo_fork_hist[CAR_RING_GEOM_FORK_WINDOW],geo_fork_i;
static uint8_t  geo_opp_ok,geo_opp_rows,geo_straight_recent,geo_straight_hist[CAR_RING_GEOM_STRAIGHT_HIST];
static uint8_t  geo_straight_i;
static float    geo_fork_angle,geo_slope_up,geo_slope_dn,geo_opp_slope;
static int      geo_apex;

/* ---- 环岛（左右对称）---- */
#define RING_STAGE_IDLE     0
#define RING_STAGE_ENTER    1
#define RING_STAGE_INSIDE   2
#define RING_STAGE_EXIT     3
static struct {
    int8_t  side;                       /* 0=无, -1=左环, +1=右环 */
    int8_t  stage;                      /* RING_STAGE_* */
    uint8_t votes, votes_med;
    uint8_t entered, enter_free;      /* 已开始拐入 / 开口已结束 */
    float carry;                      /* 出环时锁存的环内打角（环曲率），补线失败时用 */
    uint32_t dist0, exit_dist0, enter_free_dist; /* 触发/EXIT/开口结束时的 car_distance */
    uint32_t stage_ms, cooldown_until;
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
    ring_repair_reset();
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

/* 单侧环岛口判据（左右对称）：一侧边线相对直道基准"开口"，同时对侧（外边界）仍贴合基准。
 * 这里不再要求"岛/缺口"同帧可见——实测环岛口先出现开口、岛边线往往晚几帧才进画面，
 * 旧版本的缺口要求会让投票永远到不了确认帧数（022~024 次就是因此一次都没触发）。 */
#if CAR_RUN_LOG_ENABLE
static uint32_t ring_diag_at;
#endif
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
    /* 运动门控：只有 car_mode==RUN 且车在动时才允许触发/维持环岛状态。
     * 静止摆在环岛口、或推车时，画面同样满足“黑岛 + 单侧丢线”，
     * 会把环岛状态提前点亮（run002/003 起步就 element=3 正是这个原因），
     * 一起步就按环岛打角直接跑偏。 */
    if(car_mode!=CAR_RUN||(car_speed_left+car_speed_right)<CAR_RING_MIN_SPEED_SUM){
        if(ring.side){
            ring.side=0;ring.stage=RING_STAGE_IDLE;
            ring.cooldown_until=now+CAR_RING_COOLDOWN_MS;
        }
        ring.votes_med=0;
        return;
    }
    if(ring.side){
        if(ring.stage==RING_STAGE_INSIDE&&
           ((uint32_t)(car_distance-ring.dist0)>=CAR_RING_INSIDE_COUNTS||
            (uint32_t)(now-ring.stage_ms)>=CAR_RING_INSIDE_MAX_MS)){
            /* 环内走满 INSIDE_COUNTS（或安全超时）：进 EXIT，用补线+偏置把出环弧线走完，
             * 不再像 v4 那样一看到岛边线消失就提前退出（那会在环中间就把车拉直）。 */
            ring.stage=RING_STAGE_EXIT;ring.stage_ms=now;
            ring.exit_dist0=car_distance;
            ring.carry=previous_error;
        }
        return;
    }
    if(now<ring.cooldown_until)return;
    if(o->zebra)return;
    /* 组合判据（新）：黑岛特征 + 单侧丢线，连续 CAR_RING_MEDIUM_CONFIRM_FRAMES 帧。
     * - 黑岛只在真环岛中心出现，普通弯道/十字没有 → 压掉边线判据 20~50% 的误触发；
     * - 单侧丢线给出“已经到环岛口”和“哪一侧是环”，边线稳定判据只作为补充。 */
    /* ---- 入环判据（按材料）----
     * F0 直道：报告 4.3“环岛在直道上” → 最近 3 帧内直道成立
     * F1 单侧丢线：报告 4.3
     * F2 口确认：丢线侧出现环岛 + 角点/三角形（专利“正/倒三角形+拐点”、4.4.3“初始角点”）
     * 侧向取环岛/角点所在几何侧（专利模板），不用丢线行数定左右。 */
    /* 5 帧窗口投票（材料 flags 序列：不要求连续帧） */
    #define RING_VOTE_PUSH(v) do{ring_vote_hist[ring_vote_n%CAR_RING_VOTE_WINDOW]=(v);ring_vote_n++;}while(0)
    if(!o->ring_cand){RING_VOTE_PUSH(0);ring.votes_med=0;return;}
    if(!geo_straight_recent){RING_VOTE_PUSH(0);ring.votes_med=0;return;}
    /* 材料 4.3：环岛出现在哪侧，环岛就在哪侧（黑环侧=开口侧）；用岛/角点几何侧定侧 */
    if(geo_side_major==0){RING_VOTE_PUSH(0);ring.votes_med=0;return;}
    side=(int)geo_side_major;
    if(geo_notch<CAR_RING_LOST_MIN_ROWS){RING_VOTE_PUSH(0);ring.votes_med=0;return;}   /* 该侧开口 */
    /* 4.4.3 角点序列（>=2 次）+ 专利三角形（窗口内出现过） */
    if(!geo_corner2_recent){RING_VOTE_PUSH(0);ring.votes_med=0;return;}
    if(!geo_fork_recent){RING_VOTE_PUSH(0);ring.votes_med=0;return;}
    RING_VOTE_PUSH(1);
    {
        int vc=0,k3;
        for(k3=0;k3<CAR_RING_VOTE_WINDOW;k3++)vc+=ring_vote_hist[k3]?1:0;
        ring.votes_med=(uint8_t)vc;
    }
    if(ring.votes_med>=CAR_RING_VOTE_MIN){
        ring.side=(int8_t)side;ring.stage=RING_STAGE_ENTER;ring.stage_ms=now;
        ring.dist0=car_distance;ring.exit_dist0=car_distance;
        ring.votes_med=0;ring.entered=0;ring.enter_free=0;ring_vote_n=0;{int k4;for(k4=0;k4<CAR_RING_VOTE_WINDOW;k4++)ring_vote_hist[k4]=0;}
    }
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
    ring_isl_area=0;                                     /* P0-a：本帧未命中时面积记 0 */
    for(y=0;y<RH;y++)for(x=0;x<RW;x++){
        const uint8_t *row=im+((y*2)*CAR_IMAGE_W);
        mask[y*RW+x]=(row[x*2]<=128)?1:0;
    }
    for(y=0;y<RH;y++){
        for(x=0;x<RW;x++){
            int a,x0,x1,y0,y1,top,sx=0,sy=0;
            if(mask[y*RW+x]!=1)continue;
            a=0;x0=x;x1=x;y0=y;y1=y;top=0;
            stk[top++]=(int16_t)(y*RW+x);mask[y*RW+x]=2;
            while(top>0){
                int q=stk[--top];int qy=q/RW,qx=q-qy*RW;
                a++;sx+=qx;sy+=qy;                       /* P0-a：质心累加 */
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
                if(good>=2){
                    found=1;
                    ring_isl_area=(uint16_t)a;
                    ring_isl_cx=(uint8_t)(sx/a);
                    ring_isl_cy=(uint8_t)(sy/a);
                }
            }
        }
    }
    if(found){if(hold<3)hold++;}else if(hold>0)hold--;
    /* P0-a：岛面积历史与增长标志（只记录） */
    {
        int k;
        for(k=CAR_RING_ISLAND_HIST-1;k>0;k--)ring_isl_hist[k]=ring_isl_hist[k-1];
        ring_isl_hist[0]=ring_isl_area;
        if(ring_isl_hist[CAR_RING_ISLAND_GROW_FRAMES]>0 &&
           (uint32_t)ring_isl_area*100u >= (uint32_t)ring_isl_hist[CAR_RING_ISLAND_GROW_FRAMES]*(100u+CAR_RING_ISLAND_GROW_PCT))
            ring_isl_growing=1;
        else ring_isl_growing=0;
    }
    return (uint8_t)(hold>=2);
}

#if CAR_RING_MOUTH_LOG_ONLY
/* P0-a：环岛口图像特征（定义与 work/ring_mouth/common.py 一致），只记录不控制。 */
static void ring_mouth_scan(const uint8_t *im,uint8_t zebra)
{
    const int tops_n=12*148;                    /* 顶端白带：x20..167, y0..11 */
    const int ctr_n=(147-40+1)*(104-25+1);
    const int front_n=(117-70+1)*(69-25+1);
    const int far_n=(167-20+1)*(51-15+1);
    int x,y,white=0,ctr_black=0,front_black=0,far_black=0;
    int tops_white=0,sep=0,near_sum=0,near_cnt=0,vhole=0;
    for(y=0;y<CAR_IMAGE_H;y++){
        int row_left=-1,row_right=-1,run_black=0;
        for(x=0;x<CAR_IMAGE_W;x++){
            int w=im[y*CAR_IMAGE_W+x]!=0;
            if(w){
                white++;if(row_left<0)row_left=x;row_right=x;run_black=0;
                if(y<=11&&x>=20&&x<=167)tops_white++;
            }else{
                run_black++;
                if(y>=8&&y<=22&&run_black>sep)sep=run_black;
                if(y>=25&&y<=104&&x>=40&&x<=147)ctr_black++;
                if(y>=25&&y<=69&&x>=70&&x<=117)front_black++;
                if(y>=15&&y<=51&&x>=20&&x<=167)far_black++;
            }
        }
        if(row_left>=0&&y>=90){near_sum+=row_right-row_left+1;near_cnt++;}
    }
    /* 逐列“白-黑-白”：最上白与最下白之间夹 ≥2 行黑 = 向前分叉 */
    for(x=0;x<CAR_IMAGE_W;x++){
        int top=-1,bot=-1,yy;
        for(y=0;y<CAR_IMAGE_H;y++){if(im[y*CAR_IMAGE_W+x]){if(top<0)top=y;bot=y;}}
        if(top<0||bot-top<6)continue;
        yy=top+1;
        while(yy<bot){
            if(!im[yy*CAR_IMAGE_W+x]){
                int s=yy;
                while(yy<bot&&!im[yy*CAR_IMAGE_W+x])yy++;
                if(yy-s>=2){vhole++;break;}
            }else yy++;
        }
    }
    {
        int wf=white*100/(CAR_IMAGE_W*CAR_IMAGE_H);
        int ctrp=ctr_black*100/ctr_n;
        int frontp=front_black*100/front_n;
        int farp=far_black*100/far_n;
        int topsp=tops_white*100/tops_n;
        int nearw=near_cnt?near_sum/near_cnt:0;
        int A=(topsp>=CAR_RING_MOUTH_TOPS_MIN)&&(farp<=55)&&(ctrp<=15)&&(wf>=60)&&(nearw>=155)
              &&(vhole>=CAR_RING_MOUTH_VHOLE_COLS);
        int B=(frontp>=90)&&(ctrp>=80)&&(wf<=40)&&(topsp>=CAR_RING_MOUTH_TOPS_B_MIN);
        ring_mouth_vhole=(uint8_t)(vhole>255?255:vhole);
        ring_mouth_tops=(uint8_t)(topsp>100?100:(topsp<0?0:topsp));
        ring_mouth_topsep=(uint8_t)(sep>255?255:sep);
        ring_mouth_ok=(uint8_t)(A||B);
        ring_mouth_flags=(uint8_t)((ring_isl_area?1u:0u)|(ring_mouth_ok?2u:0u)|
                                   (ring_isl_growing?4u:0u)|(car_imu_ok?8u:0u)|(zebra?16u:0u)|
                                   ((ring_isl_cx>=94)?32u:0u)|((ring_isl_cy<95)?64u:0u));
    }
}
#endif

#if CAR_RING_GEOM_LOG_ONLY
/* ---- P0-b 入环几何：外边界 + 拐点 + 三角形/分叉 + 对侧直道（按材料）---- */
static int16_t geo_l[CAR_IMAGE_H], geo_r[CAR_IMAGE_H];

/* 边线窗口最小二乘拟合 x=a*y+b；use_left=1 左边界（x>1 有效），0 右边界（x<W-2 有效） */
static int geo_fit_rows(const int16_t *edge,int y0,int y1,int use_left,float *pa,float *pb)
{
    int y,n=0; float sy=0,sx=0,syy=0,syx=0;
    for(y=y0;y<=y1;y++){
        int v=edge[y];
        if(v<0)continue;
        if(use_left){ if(v<=1)continue; } else { if(v>=CAR_IMAGE_W-2)continue; }
        sy+=(float)y; sx+=(float)v; syy+=(float)y*(float)y; syx+=(float)y*(float)v; n++;
    }
    if(n<4)return 0;
    {
        float den=(float)n*syy-sy*sy;
        if(fabsf(den)<1e-6f)return 0;
        *pa=((float)n*syx-sy*sx)/den;
        *pb=(sx-*pa*sy)/(float)n;
    }
    return n;
}

static void ring_geom_scan(const uint8_t *im,const track_result_t *o)
{
    int x,y,k,side,run,best_run,lo,hi,start,corner,last_row,py,px,ll,rr;
    const int16_t *e,*opp;
    float a1,b1,a2,b2;
    /* 图像外边界（每行最左/最右白点） */
    for(y=0;y<CAR_IMAGE_H;y++){
        int l=-1,r=-1;
        for(x=0;x<CAR_IMAGE_W;x++){
            if(im[y*CAR_IMAGE_W+x]){ if(l<0)l=x; r=x; }
        }
        geo_l[y]=(int16_t)l; geo_r[y]=(int16_t)r;
    }
    /* 丢线行数（外边界） */
    ll=0;rr=0;
    for(y=CAR_RING_LOST_TOP;y<=CAR_RING_LOST_BOTTOM;y++){
        if(geo_l[y]>=0&&geo_l[y]<=1)ll++;
        if(geo_r[y]>=CAR_IMAGE_W-2)rr++;
    }
    geo_ll=(uint8_t)clampi(ll,0,255); geo_rr=(uint8_t)clampi(rr,0,255);
    /* 侧向：环岛/角点所在几何侧优先（专利模板：环岛在哪侧，三角形/角点就在哪侧） */
    if(ring_isl_area>0)side=(ring_isl_cx>=47)?1:-1;
    else if(ll>rr+3)side=-1;
    else if(rr>ll+3)side=1;
    else side=0;
    geo_side=(int8_t)side;
    /* 开口带：开口侧连续丢线最长行段 */
    run=0;best_run=0;lo=0;hi=0;start=0;
    if(side!=0){
        e=(side<0)?geo_l:geo_r;
        for(y=CAR_RING_LOST_TOP;y<=CAR_RING_LOST_BOTTOM;y++){
            int lost=(e[y]<0)||((side<0)?(e[y]<=1):(e[y]>=CAR_IMAGE_W-2));
            if(lost){ if(run==0)start=y; run++; if(run>best_run){best_run=run;lo=start;hi=y;} }
            else run=0;
        }
    }
    geo_notch=(uint8_t)clampi(best_run,0,255);
    /* 拐点（4.4.3 初始角点）：开口侧边线斜率突变 */
    corner=0;last_row=0;py=-1;px=0;
    if(side!=0){
        for(y=CAR_RING_GEOM_CORNER_TOP;y<=CAR_RING_GEOM_CORNER_BOT;y++){
            int v=e[y]; float sl;
            if(v<0||((side<0)?(v<=1):(v>=CAR_IMAGE_W-2))){py=-1;continue;}
            if(py>=0&&y-py<=2){
                sl=(float)(v-px)/(float)(y-py);
                if(fabsf(sl)>=CAR_RING_GEOM_CORNER_JUMP){corner++;last_row=y;}
            }
            py=y;px=v;
        }
    }
    geo_corner=(uint8_t)(corner>7?7:corner);
    geo_corner_row4=(uint8_t)clampi(last_row/4,0,31);
    /* 三角形/分叉（专利）：开口带上下两段边线拟合，求夹角与顶点 */
    geo_fork_angle=0.0f;geo_slope_up=0.0f;geo_slope_dn=0.0f;geo_apex=999;
    if(side!=0&&best_run>=4){
        int n1,n2,fy0,fy1,ny0,ny1;
        fy0=lo-25;if(fy0<0)fy0=0; fy1=lo-2;
        ny0=hi+2; ny1=hi+25;if(ny1>CAR_IMAGE_H-1)ny1=CAR_IMAGE_H-1;
        n1=geo_fit_rows(e,fy0,fy1,(side<0)?1:0,&a2,&b2);
        n2=geo_fit_rows(e,ny0,ny1,(side<0)?1:0,&a1,&b1);
        if(n1>=4&&n2>=4&&fabsf(a1-a2)>1e-4f){
            geo_slope_up=a2;geo_slope_dn=a1;
            geo_fork_angle=fabsf(atanf(a1)-atanf(a2))*57.29578f;
            geo_apex=(int)((b2-b1)/(a1-a2));
        }
    }
    /* 对侧直道（专利：另一侧边界完整、近似直线） */
    geo_opp_ok=0;geo_opp_rows=0;geo_opp_slope=0.0f;
    if(side!=0){
        int rows=0;
        opp=(side<0)?geo_r:geo_l;
        for(y=CAR_RING_LOST_TOP;y<=CAR_RING_LOST_BOTTOM;y++){
            if(opp[y]>1&&opp[y]<CAR_IMAGE_W-2)rows++;
        }
        geo_opp_rows=(uint8_t)clampi(rows,0,255);
        {
            int n=geo_fit_rows(opp,55,85,(side>0)?1:0,&a1,&b1);
            geo_opp_slope=a1;
            if(rows>=CAR_RING_GEOM_OPP_MIN_ROWS&&n>=5&&fabsf(a1)<=CAR_RING_GEOM_OPP_SLOPE_MAX)geo_opp_ok=1;
        }
    }
    /* 跨帧序列（材料：角点→黑环→三角形，不是同一帧） */
    geo_side_hist[geo_side_i]=(int8_t)side;
    geo_side_i=(uint8_t)((geo_side_i+1u)%CAR_RING_GEOM_SIDE_HIST);
    {
        int k2,l2=0,r2=0;
        for(k2=0;k2<CAR_RING_GEOM_SIDE_HIST;k2++){
            if(geo_side_hist[k2]<0)l2++;
            else if(geo_side_hist[k2]>0)r2++;
        }
        geo_side_major=(l2>=2)?-1:((r2>=2)?1:0);
    }
    geo_corner_hist[geo_corner_i]=(uint8_t)((geo_corner>=1)?1u:0u);
    geo_corner_i=(uint8_t)((geo_corner_i+1u)%CAR_RING_GEOM_CONFIRM_FRAMES);
    geo_corner_recent=0;
    for(k=0;k<CAR_RING_GEOM_CONFIRM_FRAMES;k++)if(geo_corner_hist[k])geo_corner_recent=1;
    /* 4.4.3 角点序列：窗口内出现 >=2 次角点（初始角点 + 另一角点） */
    {
        int nc=0;
        for(k=0;k<CAR_RING_GEOM_CONFIRM_FRAMES;k++)if(geo_corner_hist[k])nc++;
        geo_corner2_recent=(uint8_t)(nc>=2);
    }
    geo_fork_hist[geo_fork_i]=(uint8_t)((geo_fork_angle>=CAR_RING_GEOM_FORK_ANGLE_DEG&&geo_apex<=CAR_RING_GEOM_APEX_TOP)?1u:0u);
    geo_fork_i=(uint8_t)((geo_fork_i+1u)%CAR_RING_GEOM_FORK_WINDOW);
    geo_fork_recent=0;
    for(k=0;k<CAR_RING_GEOM_FORK_WINDOW;k++)if(geo_fork_hist[k])geo_fork_recent=1;
    /* 标志位 */
    geo_flags=0;
    if(ring_isl_area>0)geo_flags|=1u;
    if(side<0)geo_flags|=2u;
    if(side>0)geo_flags|=4u;
    if(geo_corner2_recent)geo_flags|=8u; /* 4.4.3 角点序列（>=2 次） */
    if(geo_opp_ok)geo_flags|=16u;
    if(geo_straight_recent)geo_flags|=32u;
    if(ring_isl_growing)geo_flags|=64u;
    if(o->zebra)geo_flags|=128u;
}
#endif

void track_process(uint8_t *im,uint32_t now,track_result_t *o)
{
    int y,n,j,best,contrast,valid=0,weight_sum=0;
    int wide_both=0,open_l=0,open_r=0,split_rows=0,normal_rows=0;
    int split_vote=0,ring_hint=0;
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
    /* 黑岛特征：环岛中心“被白路包围的黑色岛”。现在它是环岛触发的主证据
     * （原来只在 CAR_RING_ENABLE=0 时用来显示/记录；现在常开，和控制共用）。 */
    o->ring_cand=ring_island_scan(im);
#if CAR_RING_GEOM_LOG_ONLY
    /* 直道记忆：每帧便宜更新 */
    geo_straight_hist[geo_straight_i]=ring_straight_ahead;
    geo_straight_i=(uint8_t)((geo_straight_i+1u)%CAR_RING_GEOM_STRAIGHT_HIST);
    geo_straight_recent=0;
    {int kg;for(kg=0;kg<CAR_RING_GEOM_STRAIGHT_HIST;kg++)if(geo_straight_hist[kg])geo_straight_recent=1;}
    /* 重几何（全图外边界+拟合）只在环岛候选/丢线时算，避免拖慢 50Hz 图像处理 */
    if(o->ring_cand||ring.side||ring_left_lost>=CAR_RING_LOST_MIN_ROWS||ring_right_lost>=CAR_RING_LOST_MIN_ROWS)
        ring_geom_scan(im,o);
    else{
        geo_side=0;geo_side_major=0;geo_flags=0;
        geo_ll=(uint8_t)clampi(ring_left_lost,0,255);geo_rr=(uint8_t)clampi(ring_right_lost,0,255);
        geo_notch=0;geo_corner=0;geo_corner_row4=0;geo_corner_recent=0;geo_corner2_recent=0;
        geo_fork_angle=0.0f;geo_apex=999;geo_fork_recent=0;geo_opp_ok=0;geo_opp_rows=0;geo_opp_slope=0.0f;
        geo_corner_hist[geo_corner_i]=0;geo_corner_i=(uint8_t)((geo_corner_i+1u)%CAR_RING_GEOM_CONFIRM_FRAMES);
        geo_fork_hist[geo_fork_i]=0;geo_fork_i=(uint8_t)((geo_fork_i+1u)%CAR_RING_GEOM_FORK_WINDOW);
        geo_side_hist[geo_side_i]=0;geo_side_i=(uint8_t)((geo_side_i+1u)%CAR_RING_GEOM_SIDE_HIST);
    }
#endif
#if CAR_RING_MOUTH_LOG_ONLY
    ring_mouth_scan(im,o->zebra);   /* P0-a：只计算口特征/岛面积并写日志，不参与控制 */
#endif
    /* ---- 元素识别 ---- */
    ring_split_rows=split_rows;
    /* 环岛口仲裁：黑岛 + 单侧丢线 = 环岛口候选。此时禁止十字判据计数，
     * 否则十字会先按“锁存直行”抢走环岛口（166~169 次数据里环岛口 element=1 已证实）。 */
    {
        int hint_l=ring_left_lost>=CAR_RING_LOST_MIN_ROWS&&ring_right_lost<CAR_RING_OTHER_LOST_MAX_ROWS;
        int hint_r=ring_right_lost>=CAR_RING_LOST_MIN_ROWS&&ring_left_lost<CAR_RING_OTHER_LOST_MAX_ROWS;
        ring_hint=CAR_RING_ENABLE&&((ring.side!=0)||(o->ring_cand&&(hint_l||hint_r)));
    }
    cross_count=(CAR_CROSS_ENABLE && !ring_hint && wide_both>=CAR_CROSS_WIDE_ROWS && split_rows<6)?cross_count+1:0; /* 十字：白路横贯整幅的行数（环岛口候选时不判十字） */
    hole_count=(CAR_OBSTACLE_ENABLE && split_rows>=5 && wide_both<10 && open_l<14 && open_r<14)?hole_count+1:0;
    if(!ring.side)ring_repair_save_ref(o,row_seen,road_width,now);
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
    /* P0-b 环岛几何诊断包：环岛候选/状态期间 40ms 一包，其余 200ms。
     * 映射：misses=side(1左/2右), both=flags, gap=左丢线, turn=右丢线, needed=开口带行数,
     *       relatched=角点<<5|行/4, p2_reason=岛面积/8, entry_elapsed_ms=geom1, entry_counts=geom2 */
    {
        uint32_t ring_diag_period=(ring.side||o->ring_cand)?40u:200u;
        if((uint32_t)(now-ring_diag_at)>=ring_diag_period){
            uint32_t elapsed=ring.side?(uint32_t)(now-ring.stage_ms):0u;
            uint32_t counts=ring.side?(uint32_t)(car_distance-ring.dist0):0u;
            uint32_t g1,g2;
            int ang=(int)(geo_fork_angle+0.5f),apex=geo_apex,opp=geo_opp_rows,su,du;
            ring_diag_at=now;
            if(elapsed>4095u)elapsed=4095u;
            if(counts>0xFFFFFu)counts=0xFFFFFu;
            if(ang<0)ang=0;if(ang>90)ang=90;
            if(apex<0)apex=0;if(apex>127)apex=127;
            if(opp>63)opp=63;
            su=clampi((int)(geo_slope_up*2.0f+4.5f),0,7);
            du=clampi((int)(geo_slope_dn*2.0f+8.5f),0,15);
            g1=(elapsed&0xFFFu)|((uint32_t)ang<<12)|((uint32_t)apex<<19)|((uint32_t)opp<<26);
            g2=(counts&0xFFFFFu)|((uint32_t)clampi((int)(geo_opp_slope*16.0f+16.5f),0,31)<<20)|
               ((uint32_t)su<<25)|((uint32_t)du<<28);
            run_log_ring(now,
                         ring.side?(uint8_t)ring.stage:(o->ring_cand?9u:0u),
                         ring.side?ring.votes_med:(o->ring_cand?1u:0u),
                         (uint8_t)geo_flags,
                         geo_ll,
                         geo_rr,
                         geo_notch,
                         (uint8_t)((geo_side<0)?1u:((geo_side>0)?2u:0u)),
                         (uint8_t)((geo_corner<<5)|geo_corner_row4),
                         (uint8_t)clampi((int)(ring_isl_area/8),0,255));
            run_log_ring_ext(g1,g2,geo_flags);
        }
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
        ring_repair_in_t rin;
        rin.im=im;
        rin.o=o;
        rin.row_seen=row_seen;
        rin.road_width=road_width;
        rin.stage=ring.stage;
        rin.ring_side=ring.side;
        rin.car_distance=car_distance;
        rin.now_ms=now;
        if(ring.stage==RING_STAGE_ENTER){
            uint32_t counts=(uint32_t)(car_distance-ring.dist0);
            float esc=1.0f+(float)counts/1500.0f*CAR_RING_ENTER_ESC_STEP;
            if(esc>CAR_RING_ENTER_ESC_MAX)esc=CAR_RING_ENTER_ESC_MAX;
            {
                int opening_open;
                if(ring.side<0) opening_open=(ring_left_lost>=CAR_RING_LOST_MIN_ROWS)||(geo_notch>=CAR_RING_LOST_MIN_ROWS);
                else            opening_open=(ring_right_lost>=CAR_RING_LOST_MIN_ROWS)||(geo_notch>=CAR_RING_LOST_MIN_ROWS);
                if(opening_open){
                    ring.enter_free=0;ring.entered=0;
                    previous_error*=0.85f;
                    lost_frames=0;o->valid=1;
                }else{
                    if(!ring.enter_free){ring.enter_free=1;ring.enter_free_dist=car_distance;}
                    if((uint32_t)(car_distance-ring.enter_free_dist)<CAR_RING_ENTER_DELAY_COUNTS){
                        previous_error*=0.85f;
                        lost_frames=0;o->valid=1;
                    }else{
                        float gerr=0.0f;
                        ring_repair_out_t rout;
                        rin.trust_side=ring_repair_pick_trust(&rin);
                        ring_repair_run(&rin,&rout);
                        if(rout.ok)gerr=rout.error;
                        previous_error=clampf(gerr+(float)ring.side*CAR_RING_ENTER_BIAS_PX*esc,
                                              -CAR_STEER_ERR_LIMIT_PX,CAR_STEER_ERR_LIMIT_PX);
                        ring.entered=1;
                        lost_frames=0;o->valid=1;
                    }
                }
            }
            if(counts>=(uint32_t)((uint32_t)CAR_RING_ENTER_ANGLE_DEG*CAR_RING_COUNTS_360/360u)){
                if(!ring.entered){
                    ring.side=0;ring.stage=RING_STAGE_IDLE;
                    ring.cooldown_until=now+CAR_RING_COOLDOWN_MS;
                }else{
                    ring.stage=RING_STAGE_INSIDE;ring.stage_ms=now;
                }
            }
        }
        if(ring.stage==RING_STAGE_INSIDE){
            ring_repair_out_t rout;
            rin.trust_side=ring.side;
            if(ring_repair_run(&rin,&rout)&&rout.ok){
                float gerr=rout.error;
                if((ring.side<0&&gerr>0.0f)||(ring.side>0&&gerr<0.0f))gerr=0.0f;
                previous_error=clampf(gerr+(float)ring.side*CAR_RING_INSIDE_BIAS_PX,
                                      -CAR_STEER_ERR_LIMIT_PX,CAR_STEER_ERR_LIMIT_PX);
                lost_frames=0;o->valid=1;
            }
            else{
                uint32_t el=(uint32_t)(now-ring.stage_ms);
                if(el<CAR_RING_INSIDE_BIAS_MS){
                    float k=1.0f-(float)el/(float)CAR_RING_INSIDE_BIAS_MS;
                    previous_error=ring.side*CAR_RING_INSIDE_BIAS_PX*k;
                    lost_frames=0;o->valid=1;
                }
            }
            ring.carry=previous_error;
        }
        if(ring.stage==RING_STAGE_EXIT){
            float gerr=0.0f;
            uint32_t el;
            ring_repair_out_t rout;
            rin.trust_side=(int8_t)(-ring.side);
            el=(uint32_t)(now-ring.stage_ms);
            ring_repair_run(&rin,&rout);
            if(rout.ok)gerr=rout.error;
            if(rout.ok)
                previous_error=clampf(gerr+(float)ring.side*CAR_RING_EXIT_BIAS_PX,
                                      -CAR_STEER_ERR_LIMIT_PX,CAR_STEER_ERR_LIMIT_PX);
            else
                previous_error=clampf(ring.carry+(float)ring.side*CAR_RING_EXIT_BIAS_PX,
                                      -CAR_STEER_ERR_LIMIT_PX,CAR_STEER_ERR_LIMIT_PX);
            lost_frames=0;o->valid=1;
            if((uint32_t)(car_distance-ring.exit_dist0)>=CAR_RING_EXIT_COUNTS||el>=CAR_RING_EXIT_MS){
                ring.side=0;ring.stage=RING_STAGE_IDLE;
                ring.cooldown_until=now+CAR_RING_COOLDOWN_MS;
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
