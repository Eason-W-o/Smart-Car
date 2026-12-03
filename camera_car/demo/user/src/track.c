/* Camera-group application extension. White road / dark surrounding ground.
 * Image-only element heuristics; validate against real camera frames on the course.
 */
#include "track.h"
#include "car_control.h"
#include "run_log.h"
#include <string.h>
#include <math.h>
#include <stdlib.h>

typedef struct { int l, r; } run_t;
static float road_width[CAR_IMAGE_H], previous_error;
static float band_w[CAR_IMAGE_H];   /* 环岛白带逐行实测宽度（图像学习，不依赖直道模型） */
static float speed_factor_smooth=1.0f;   /* 速度比例低通，避免误差抖动→油门忽高忽低 */
static uint32_t element_since;
static track_element_t active;
static int cross_count, hole_count;
static int obstacle_side;
static uint8_t lost_frames;
static uint8_t row_seen[CAR_IMAGE_H];
static float cross_latch;   /* 十字里锁存的偏差（进入十字瞬间），用来直行通过 */
static int ring_split_rows;   /* 本帧“白路被岛切成两段”的行数（诊断用） */
static int frame_wide_both, frame_split_rows;   /* 本帧十字几何（供环岛触发仲裁） */
static float img_white,img_mid_black,img_front_black,img_far_black,img_top_white;
static float img_far_width,img_near_width;
static uint8_t ring_entry_ok;      /* 本帧满足“环岛入口口”图像模板 */
static uint8_t ring_entry_votes;   /* 连续满足帧数 */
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
#define RING_STAGE_EXIT     3
static struct {
    int8_t  side;                       /* 0=无, -1=左环, +1=右环 */
    int8_t  stage;                      /* RING_STAGE_* */
    uint8_t votes, votes_strong, votes_med;
    uint8_t have_ref;
    uint8_t peak_valid;
    uint8_t enter_ready;              /* ENTER 阶段连续看到“岛边线”的帧数 */
    uint8_t inside_lost, exit_ready;  /* INSIDE 里岛边线消失计数 / EXIT 里两侧恢复计数 */
    float carry;                      /* 出环时锁存的环内打角（环曲率），补线失败时用 */
    uint32_t dist0, exit_dist0;       /* 触发时的 car_distance / 进 EXIT 时的 car_distance（按距离分阶段） */
    int8_t trust_side;                /* 补线时信哪条边：-1=信左线补右线，+1=信右线补左线 */
    float peak;                       /* ENTER 阶段信边线（左环=左线）弧度的峰值 */
    uint8_t ref_left[CAR_IMAGE_H], ref_right[CAR_IMAGE_H]; /* 0=该行无基准 */
    uint32_t stage_ms, ref_ms, cooldown_until;
    uint32_t island_ms, side_ms, exit_end_ms, cross_until;
    uint8_t  mouth_events;              /* 已经过几个环岛口（先经过出口，第 2 个才是入口） */
    uint8_t  mouth_active;
    int8_t   mouth_last_side;
    uint32_t mouth_first_dist, mouth_last_ms;
    uint32_t lap_start_dist, lap_len;    /* 起终点斑马线距离 / 上一圈圈长（用于定位环岛入口窗口） */
    uint8_t  lap_valid;   /* 黑岛/单侧丢线“最近看到”时间、出环结束时间 */
    int8_t   last_side;                          /* 最近一次判出的环岛侧 */
    float    exit_carry;                         /* 出环结束时的打角，用于平滑过渡 */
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
    memset(band_w,0,sizeof(band_w));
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

/* 由“单侧丢线”判环岛侧：左丢/右在 = 左环(-1)，右丢/左在 = 右环(+1)。
 * 这是“到没到环岛口”的判据；是不是环岛由 ring_island_scan 的黑岛证据保证。 */
static int ring_open_side(void)
{
    int l=ring_left_lost>=CAR_RING_LOST_MIN_ROWS&&ring_right_lost<CAR_RING_OTHER_LOST_MAX_ROWS;
    int r=ring_right_lost>=CAR_RING_LOST_MIN_ROWS&&ring_left_lost<CAR_RING_OTHER_LOST_MAX_ROWS;
    if(l&&!r)return -1;
    if(r&&!l)return 1;
    return 0;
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
            ring.carry=previous_error;ring.exit_ready=0;
        }
        return;
    }
    if(now<ring.cooldown_until)return;
    if(o->zebra){
        /* 起终点斑马线：更新圈起点和圈长估计 */
        if(ring.lap_valid){
            uint32_t len=(uint32_t)(car_distance-ring.lap_start_dist);
            if(len>20000u)ring.lap_len=ring.lap_len?((ring.lap_len*3u+len)/4u):len;
        }
        ring.lap_start_dist=car_distance;ring.lap_valid=1;
        return;
    }
    /* 组合判据（2026-12-03 调）：黑岛 + 单侧丢线不必同帧出现，用“最近看到”的记忆窗口。
     * 原因：岛要拍到才亮几帧、单侧丢线又在另一个时刻出现，要求同帧会让大多数环岛口进不去。 */
    if(o->ring_cand)ring.island_ms=now;
    side=ring_open_side();
    if(!side)side=ring_evidence();
    if(!side&&edge_rows_l<=CAR_RING_EDGE_LOST_ROWS&&edge_rows_r>=CAR_RING_EDGE_MIN_ROWS)side=-1;
    if(!side&&edge_rows_r<=CAR_RING_EDGE_LOST_ROWS&&edge_rows_l>=CAR_RING_EDGE_MIN_ROWS)side=1;
    if(side){ring.side_ms=now;ring.last_side=(int8_t)side;}
    {
        uint8_t have_island=(ring.island_ms&&(uint32_t)(now-ring.island_ms)<=CAR_RING_ISLAND_MEMORY_MS);
        uint8_t have_side  =(ring.side_ms&&(uint32_t)(now-ring.side_ms)<=CAR_RING_SIDE_MEMORY_MS);
        /* 十字正在通过 / 刚通过：禁止触发环岛（十字出口的单侧丢线+黑岛误亮会假触发） */
        if(active==TRACK_CROSS){ring.cross_until=now+CAR_RING_CROSS_BLOCK_MS;ring.votes_med=0;return;}
        if(ring.cross_until&&(int32_t)(now-ring.cross_until)<0){ring.votes_med=0;return;}
        /* ---- 按“圈内距离”定位入口口（替代口计数）----
         * 实测：环岛入口在每圈末段，约在下一个起终点斑马线前 24k 计数（≈一圈的 87%）；
         * 先经过的出口口在约 72% 处，会被这个窗口自然排除。 */
        /* 十字几何：白路横贯整幅、但几乎不被岛切开 → 这是十字不是环岛口，不触发 */
        if(frame_wide_both>=CAR_CROSS_WIDE_ROWS&&frame_split_rows<CAR_RING_SPLIT_MIN_ROWS)return;
        /* 纯图像入口口模板（连续 2 帧）；出口型几何直接排除 */
        if(img_top_white<=0.12f||img_far_black>=0.70f){ring_entry_votes=0;ring.votes_med=0;return;}
        if(img_far_width>CAR_RING_ENTRY_FAR_W_MAX){ring_entry_votes=0;ring.votes_med=0;return;}
        if(ring_entry_ok){if(ring_entry_votes<250)ring_entry_votes++;}else ring_entry_votes=0;
        if(ring_entry_votes>=2){
            if(!side)side=ring.last_side;
            if(!side)side=(ring.side?ring.side:-1);   /* 仍无方向：按左环先试（可被下一次修正） */
            ring.side=ring.last_side?ring.last_side:(int8_t)side;
            ring.stage=RING_STAGE_ENTER;ring.stage_ms=now;
            ring.dist0=car_distance;ring.exit_dist0=car_distance;
            ring.votes_med=0;ring.peak_valid=0;ring.peak=0;ring.enter_ready=0;ring.trust_side=ring.side;
            ring.mouth_events=0;ring.mouth_active=0;
        }
    }
}

/* 白带中心跟踪（图像驱动，替代原来的“直道基准+路宽模型补线”）
 * - 左右边界都可见的行：直接用真实中点，并学习该行白带宽度；
 * - 只有一侧可见：用“最近学习到的该行实测宽度”推另一侧（不是直道模型），并限制跳变；
 * - 远/近行中心差作为曲率前馈，环内持续弯靠前馈预判，不靠 P 硬追。
 * 返回 0 表示本帧没有足够有效行。 */
static int ring_band_follow(const track_result_t *o,float *err,float *curv)
{
    int y,rows=0,wsum=0,far_n=0,near_n=0,mn=0;
    float sum=0.0f,far_c=0.0f,near_c=0.0f,prev_c=-1.0f,med_w=0.0f;
    float tmp[CAR_IMAGE_H];
    /* 先算本帧已学习的白带宽度中位数：边界不可用行用它兜底 */
    for(y=CAR_LOOKAHEAD_ROW-CAR_LOOKAHEAD_HALF_WINDOW;
        y<=CAR_LOOKAHEAD_ROW+CAR_LOOKAHEAD_HALF_WINDOW;y++)
        if(band_w[y]>1.0f)tmp[mn++]=band_w[y];
    if(mn)med_w=tmp[mn/2];
    for(y=CAR_LOOKAHEAD_ROW-CAR_RING_BAND_WIDE;
        y<=CAR_LOOKAHEAD_ROW+CAR_RING_BAND_WIDE;y++){
        int l,r,w,wt;
        float c,limit;
        if(y<0||y>=CAR_IMAGE_H)continue;
        if(!row_seen[y])continue;
        l=o->left[y];r=o->right[y];
        if(l>1&&r<CAR_IMAGE_W-2){
            w=r-l+1;
            band_w[y]=band_w[y]>0.0f?(1.0f-CAR_RING_BAND_FILTER)*band_w[y]+CAR_RING_BAND_FILTER*(float)w:(float)w;
            c=((float)l+(float)r)*0.5f;
            limit=(float)w*0.45f;
        }else if(band_w[y]>1.0f){
            w=(int)band_w[y];
            if(l<=1&&r<CAR_IMAGE_W-2){l=r-w;if(l<0)l=0;}
            else if(r>=CAR_IMAGE_W-2&&l>1){r=l+w;if(r>CAR_IMAGE_W-1)r=CAR_IMAGE_W-1;}
            else continue;
            c=((float)l+(float)r)*0.5f;
            limit=(float)w*0.45f;
        }else{
            /* 两侧边界都不可用（环内白带占满画面）：用跟踪器给出的中线 */
            if(o->mid[y]<=0||o->mid[y]>=CAR_IMAGE_W-1)continue;
            if(med_w<=1.0f)continue;
            w=(int)med_w;c=(float)o->mid[y];limit=(float)w*0.6f;
        }
        if(prev_c>0.0f&&fabsf(c-prev_c)>limit)continue;
        prev_c=c;
        wt=CAR_LOOKAHEAD_ROW+CAR_RING_BAND_WIDE-y+1;
        if(wt<=0)continue;
        sum+=c*(float)wt;wsum+=wt;rows++;
        if(y<=CAR_LOOKAHEAD_ROW-4){far_c+=c;far_n++;}
        else if(y>=CAR_LOOKAHEAD_ROW+4){near_c+=c;near_n++;}
    }
    if(wsum<6||rows<2)return 0;
    *err=sum/(float)wsum-CAR_IMAGE_W*0.5f;
    *curv=(far_n&&near_n)?(far_c/(float)far_n-near_c/(float)near_n):0.0f;
    return 1;
}

/* 环内兜底：用“岛边线 + 本帧学习到的白带宽度一半”算白带中心。
 * 环内图像里岛边缘通常一直可见，比固定偏置可靠。 */
static int ring_island_center(const track_result_t *o,float *err)
{
    int y,rows=0,mn=0;
    float sum=0.0f,med_w=0.0f,tmp[CAR_IMAGE_H];
    for(y=CAR_LOOKAHEAD_ROW-CAR_RING_BAND_WIDE;
        y<=CAR_LOOKAHEAD_ROW+CAR_RING_BAND_WIDE;y++){
        if(y<0||y>=CAR_IMAGE_H)continue;
        if(band_w[y]>1.0f)tmp[mn++]=band_w[y];
    }
    if(mn)med_w=tmp[mn/2];
    if(med_w<=1.0f)return 0;
    for(y=CAR_LOOKAHEAD_ROW-CAR_RING_BAND_WIDE;
        y<=CAR_LOOKAHEAD_ROW+CAR_RING_BAND_WIDE;y++){
        int wt;
        float c;
        if(y<0||y>=CAR_IMAGE_H)continue;
        if(!row_seen[y])continue;
        if(ring.side<0){
            if(o->left[y]<=1)continue;
            c=(float)o->left[y]+med_w*0.5f;
        }else{
            if(o->right[y]>=CAR_IMAGE_W-2)continue;
            c=(float)o->right[y]-med_w*0.5f;
        }
        wt=CAR_RING_BAND_WIDE+1-abs(y-CAR_LOOKAHEAD_ROW);
        if(wt<=0)continue;
        sum+=c*(float)wt;rows++;
    }
    if(rows>=3){
        *err=clampf(sum/(float)rows-CAR_IMAGE_W*0.5f,-CAR_STEER_ERR_LIMIT_PX,CAR_STEER_ERR_LIMIT_PX);
        return 1;
    }
    /* 内侧（岛边）不可用：改用外侧边线 − 半带宽（环内白带外侧边界通常可见） */
    sum=0.0f;rows=0;
    for(y=CAR_LOOKAHEAD_ROW-CAR_RING_BAND_WIDE;
        y<=CAR_LOOKAHEAD_ROW+CAR_RING_BAND_WIDE;y++){
        int wt;
        float c;
        if(y<0||y>=CAR_IMAGE_H)continue;
        if(!row_seen[y])continue;
        if(o->right[y]>=CAR_IMAGE_W-2&&o->left[y]<=1)continue;
        if(ring.side<0){
            if(o->right[y]>=CAR_IMAGE_W-2)continue;
            c=(float)o->right[y]-med_w*0.5f;
        }else{
            if(o->left[y]<=1)continue;
            c=(float)o->left[y]+med_w*0.5f;
        }
        wt=CAR_RING_BAND_WIDE+1-abs(y-CAR_LOOKAHEAD_ROW);
        if(wt<=0)continue;
        sum+=c*(float)wt;rows++;
    }
    if(rows<3)return 0;
    *err=clampf(sum/(float)rows-CAR_IMAGE_W*0.5f,-CAR_STEER_ERR_LIMIT_PX,CAR_STEER_ERR_LIMIT_PX);
    return 1;
}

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
    int split_vote=0,ring_hint=0;
    float center=CAR_IMAGE_W*0.5f,weighted=0;
    float curv_far=0,curv_near=0;
    int curv_far_n=0,curv_near_n=0;
    run_t runs[24];
    memset(o,0,sizeof(*o));
    memset(row_seen,0,sizeof(row_seen));
    memset(band_w,0,sizeof(band_w));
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
    /* 黑岛特征：环岛中心“被白路包围的黑色岛”。现在它是环岛触发的主证据
     * （原来只在 CAR_RING_ENABLE=0 时用来显示/记录；现在常开，和控制共用）。 */
    /* ---- 环岛入口口图像特征（来自 work/环岛入口口图像特征.md）----
     * 数据：入口标准型 顶白>=0.22 & 远黑<=0.55 & 中黑<=0.15 & 白>=0.60；
     *       入口转弯型 前黑>=0.90 & 中黑>=0.80 & 白<=0.40 & 顶白>=0.20；
     *       出口型 顶白<=0.12 或 远黑>=0.70。 */
    {
        int yy,xx,n,blk;
        n=blk=0;
        for(yy=0;yy<CAR_IMAGE_H;yy+=2)for(xx=0;xx<CAR_IMAGE_W;xx+=2){n++;if(im[yy*CAR_IMAGE_W+xx]<=128)blk++;}
        img_white=n?1.0f-(float)blk/(float)n:0.0f;
        n=blk=0;
        for(yy=52;yy<=89;yy+=2)for(xx=0;xx<CAR_IMAGE_W;xx+=2){n++;if(im[yy*CAR_IMAGE_W+xx]<=128)blk++;}
        img_mid_black=n?(float)blk/(float)n:1.0f;
        n=blk=0;
        for(yy=25;yy<=69;yy+=2)for(xx=70;xx<=117;xx+=2){n++;if(im[yy*CAR_IMAGE_W+xx]<=128)blk++;}
        img_front_black=n?(float)blk/(float)n:1.0f;
        n=blk=0;
        for(yy=15;yy<=51;yy+=2)for(xx=0;xx<CAR_IMAGE_W;xx+=2){n++;if(im[yy*CAR_IMAGE_W+xx]<=128)blk++;}
        img_far_black=n?(float)blk/(float)n:1.0f;
        n=blk=0;
        for(yy=0;yy<=11;yy+=2)for(xx=20;xx<=167;xx+=2){n++;if(im[yy*CAR_IMAGE_W+xx]>128)blk++;}
        img_top_white=n?(float)blk/(float)n:0.0f;
        {   /* 远/近白带宽度均值：用该行最长白段 */
            int y2;float sw=0.0f;int cnt=0;
            for(y2=20;y2<=51;y2+=3){
                int best=0,run=0;
                for(xx=0;xx<CAR_IMAGE_W;xx++){if(im[y2*CAR_IMAGE_W+xx]>128)run++;else{if(run>best)best=run;run=0;}}
                if(run>best)best=run;
                if(best>10){sw+=(float)best;cnt++;}
            }
            img_far_width=cnt?sw/(float)cnt:0.0f;
            sw=0.0f;cnt=0;
            for(y2=90;y2<=118;y2+=3){
                int best=0,run=0;
                for(xx=0;xx<CAR_IMAGE_W;xx++){if(im[y2*CAR_IMAGE_W+xx]>128)run++;else{if(run>best)best=run;run=0;}}
                if(run>best)best=run;
                if(best>10){sw+=(float)best;cnt++;}
            }
            img_near_width=cnt?sw/(float)cnt:0.0f;
        }
        ring_entry_ok=(uint8_t)(
            ((img_top_white>=0.22f&&img_far_black<=0.55f&&img_mid_black<=0.15f&&img_white>=0.60f)||
             (img_front_black>=0.90f&&img_mid_black>=0.80f&&img_white<=0.40f&&img_top_white>=0.20f))?1u:0u);
    }
    o->ring_cand=ring_island_scan(im);
    /* ---- 元素识别 ---- */
    ring_split_rows=split_rows;
    frame_wide_both=wide_both;frame_split_rows=split_rows;
    /* 环岛口仲裁：黑岛 + 单侧丢线 = 环岛口候选。此时禁止十字判据计数，
     * 否则十字会先按“锁存直行”抢走环岛口（166~169 次数据里环岛口 element=1 已证实）。 */
    {
        int hint_l=ring_left_lost>=CAR_RING_LOST_MIN_ROWS&&ring_right_lost<CAR_RING_OTHER_LOST_MAX_ROWS;
        int hint_r=ring_right_lost>=CAR_RING_LOST_MIN_ROWS&&ring_left_lost<CAR_RING_OTHER_LOST_MAX_ROWS;
        ring_hint=CAR_RING_ENABLE&&((ring.side!=0)||(o->ring_cand&&(hint_l||hint_r)));
    }
    cross_count=(CAR_CROSS_ENABLE && !ring_hint && wide_both>=CAR_CROSS_WIDE_ROWS && split_rows<8)?cross_count+1:0; /* 十字：白路横贯整幅的行数（环岛口候选时不判十字） */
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
        /* 2026-12-03 诊断改造（字段含义看 docs/环岛诊断字段说明.md）：
         * stage=环岛状态机(0/1/2/3，未进环但看到岛=9)；votes=触发票数；
         * misses=左丢线行数, both=右丢线行数, gap=左可见行数, turn=右可见行数,
         * needed=环岛侧(0无/1左/2右), reason=黑岛标志, relatched=触发后走过的距离/100计数,
         * p2_reason 恒为 0（预留）。 */
        run_log_ring(now,ring.side?(uint8_t)ring.stage:(o->ring_cand?9u:0u),
                     ring.side?ring.votes_med:(o->ring_cand?1u:0u),
                     (uint8_t)clampi(ring_left_lost,0,255),(uint8_t)clampi(ring_right_lost,0,255),
                     (uint8_t)clampi(edge_rows_l,0,255),(uint8_t)clampi(edge_rows_r,0,255),
                     (uint8_t)(ring.side<0?1u:(ring.side>0?2u:0u)),
                     (uint8_t)(o->ring_cand?1u:0u),
                     (uint8_t)clampi((int)((car_distance-ring.lap_start_dist)/1000u),0,255));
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
        if(ring.stage==RING_STAGE_ENTER){
            int island_rows=(ring.side<0)?edge_rows_l:edge_rows_r;
            uint32_t el=(uint32_t)(now-ring.stage_ms);
            /* 不再用“对侧边线 - 路宽模型”硬算中线：环岛口附近没丢的那条边线本身在快速变化，
             * 这样算出的中心会短暂指向前进方向的反面，表现为“先往反方向打一下再拐正”。
             * 现在 ENTER 只做两件事：
             *   1) 岛边线还没出现 → 保持当前打角并缓慢回正，走直线（不产生反向假动作）；
             *   2) 连续 CAR_RING_ENTER_READY_FRAMES 帧看到岛边线 → 进 INSIDE，用岛边线补线拐进环。 */
            /* 朝环岛侧主动打角：环岛口处“中线”本身不可靠（岛边线与外侧边线的宽度差很多），
             * 只靠补线会算成直行甚至反打（实测 run001 环岛口 error=+16，方向朝直道）。
             * 这里直接用固定偏置把车头带进环口，方向 = ring.side。 */
            previous_error=clampf((float)ring.side*CAR_RING_ENTER_BIAS_PX,
                                  -CAR_STEER_ERR_LIMIT_PX,CAR_STEER_ERR_LIMIT_PX);
            lost_frames=0;o->valid=1;
            if(island_rows>=CAR_RING_EDGE_MIN_ROWS&&el>=CAR_RING_ENTER_MIN_MS){
                if(ring.enter_ready<CAR_RING_ENTER_READY_FRAMES)ring.enter_ready++;
                else{ring.stage=RING_STAGE_INSIDE;ring.stage_ms=now;ring.peak_valid=0;ring.enter_ready=0;ring.inside_lost=0;}
            }else ring.enter_ready=0;
            if(ring.stage==RING_STAGE_ENTER&&el>=CAR_RING_ENTER_MAX_MS){
                ring.stage=RING_STAGE_INSIDE;ring.stage_ms=now;ring.peak_valid=0;ring.enter_ready=0;
            }
        }
        if(ring.stage==RING_STAGE_INSIDE){
            float gerr=0.0f,curv=0.0f;
            /* 全新策略：只跟图像里的白色环道（白带中心），不再补另一侧线 */
            if(ring_band_follow(o,&gerr,&curv)){
                previous_error=clampf(gerr+CAR_RING_CURV_FF*curv,
                                      -CAR_STEER_ERR_LIMIT_PX,CAR_STEER_ERR_LIMIT_PX);
                lost_frames=0;o->valid=1;
            }else{
                float ierr;
                if(ring_island_center(o,&ierr))
                    previous_error=clampf(ierr+CAR_RING_CURV_FF*0.0f,
                                          -CAR_STEER_ERR_LIMIT_PX,CAR_STEER_ERR_LIMIT_PX);
                else
                    previous_error=ring.side*CAR_RING_INSIDE_BIAS_PX;   /* 都不可用才用固定偏置 */
                lost_frames=0;o->valid=1;
            }
            ring.carry=previous_error;
        }
        if(ring.stage==RING_STAGE_EXIT){
            uint32_t el;
            /* 出环补线：岛边线没了，只剩外侧边线 → 用外侧边线补出内侧（trust 取反），
             * 再叠加朝环侧的小偏置把出环弧线走完；补线失败时用环内锁存的打角。 */
            el=(uint32_t)(now-ring.stage_ms);
            {
                float gerr2=0.0f,curv2=0.0f;
                if(ring_band_follow(o,&gerr2,&curv2))
                    previous_error=clampf(gerr2+CAR_RING_CURV_FF*curv2+(float)ring.side*CAR_RING_EXIT_BIAS_PX,
                                          -CAR_STEER_ERR_LIMIT_PX,CAR_STEER_ERR_LIMIT_PX);
                else
                    previous_error=clampf(ring.carry+(float)ring.side*CAR_RING_EXIT_BIAS_PX,
                                          -CAR_STEER_ERR_LIMIT_PX,CAR_STEER_ERR_LIMIT_PX);
            }
            lost_frames=0;o->valid=1;
            if((uint32_t)(car_distance-ring.exit_dist0)>=CAR_RING_EXIT_COUNTS||el>=CAR_RING_EXIT_MS){
                ring.exit_carry=previous_error;ring.exit_end_ms=now;
                ring.side=0;ring.stage=RING_STAGE_IDLE;
                ring.inside_lost=ring.exit_ready=0;
                ring.cooldown_until=now+CAR_RING_COOLDOWN_MS;
            }
        }
    }
    /* 出环结束：把环内打角平滑过渡到正常巡线，避免突然回正导致沿切线冲出赛道 */
    if(!ring.side&&ring.exit_end_ms&&(uint32_t)(now-ring.exit_end_ms)<=CAR_RING_EXIT_BLEND_MS){
        float bk=(float)(uint32_t)(now-ring.exit_end_ms)/(float)CAR_RING_EXIT_BLEND_MS;
        previous_error=ring.exit_carry*(1.0f-bk)+previous_error*bk;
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
