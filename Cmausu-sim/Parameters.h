#ifndef PARAM_H
#define PARAM_H

#define maze_d_max	9999

#define W	16 //X  変更すると迷路情報の保存ができなくなるバグあり
#define H	16 //Y

#define Start_x  0 //変更しないこと
#define Start_y  0 //変更しないこと
#define Start_angle 1 // スタートする時の向き　 //変更しないこと

//↑変更しないこと
////////////////////////////////////////////////////////////////////////////////////////////////////

#define Goal_x  8
#define Goal_y  8
#define Goal_angle 2 //ゴールした直後の向き スタートの向きが1

//最短走行後、取り上げやすい位置に移動　固定値版 //コメントアウトすると範囲指定版に切り替わる
//#define Pickup_x  0	
//#define Pickup_y  0

//最短走行後、取り上げやすい位置に移動　範囲指定版
#define Not_Pickup_x_min  3		//0～15 の範囲で設定　　( j < Not_Pickup_x_min ||  Not_Pickup_x_max < j)が対象範囲
#define Not_Pickup_y_min  3

#define Not_Pickup_x_max  16
#define Not_Pickup_y_max  16

//タイヤ交換したときに変更するパラメータ
#define W_D	(220) //ホイールの直径(0.1mm)
#define W_P	(400) //エンコーダ1週のパルス数

//ジャイロ関連
#define g_1 (247)     //1度
#define l45  (11500)	//45度 左回転 11500
#define r45  (11500)	//45度 右回転 11500 10500
#define l90  (20900)	//90度 左回転
#define r90  (20900) 	//90度 右回転
#define r180  (-44000)	//180度 右回転 -44400
#define sl90  (24800)	//スラローム 23000 25000
#define sr90  (24800)	//スラローム 23000 25000//左右で同じ値でないと連続時にずれていく

#define sl90_search  (24600)	//スラローム 探索用 24900
#define sr90_search  (24600)	//スラローム 探索用 //左右で同じ値でないと連続時にずれていく

#define sl90BIG  (26200)	//スラローム 大曲
#define sr90BIG  (26200)	//スラローム 大曲

#define ul180  (47700)	//Uターン
#define ur180  (47700)	//Uターン //左右で同じ値でないと連続時にずれていく


//エンコーダ関連　memo : 1mm = 5.66 //壁切れ170 
#define s1   (1020)		//1マス直進      タイヤ削れた時：1025 1010 1050
#define s45 (690)		//45度１マス直進 タイヤ削れた時：795 
#define h1 (570)		//半マス直進 	タイヤ削れた時：525　最短用 530
#define h1_2 (550)		//半マス直進 	タイヤ削れた時：525  探索の壁切れ用

#define s45_V2 (170)	//170	//２マスVターンの距離　壁切れができない可能性が高いので実質距離で調整する
#define s45_V2_out (350)	//２マスVターンの距離　壁切れができない可能性が高いので実質距離で調整する
#define s45_V2_out_LR (400)	//２マスVターンの距離　壁切れができない可能性が高いので実質距離で調整する　壁切れ後にカーブ
#define s45_V2not (350)		//２マス斜め（Vターンではない）の距離　壁切れができない可能性が高いので実質距離で調整する
#define s45_V2notFirst (350)	//初手斜め用　２マス斜め（Vターンではない）の距離　壁切れができない可能性が高いので実質距離で調整する

#define rslsl90_search 		(910)	//スラローム 探索用 890 910
#define rslsl90_search_offset  (10)	
#define rslsr90_search 		(910)	//スラローム 探索用 890 910
#define rslsr90_search_offset  (10)


#define rslsl90 	(900)	//スラローム 664
#define rslsl90_offset  (-40)
#define rslsr90 	(900)	//スラローム 664
#define rslsr90_offset  (-40)

#define rslsl90_BIG (1500)	//スラローム 大 タイヤ削れた時：1600  1700
#define rslsl90_BIG_offset  (-170)	      //タイヤ削れた時：-100	
#define rslsr90_BIG (1500)	//スラローム 大 タイヤ削れた時：1600  1700
#define rslsr90_BIG_offset  (-170)	      //タイヤ削れた時：-100

#define usll180     (2225)	//Uターン 2240
#define usll180_fin (-1)	//Uターン 微調整
#define uslr180     (2225)	//Uターン 2240
#define uslr180_fin (-1)	//Uターン　微調整


#define r_cost 4		//迷路の重み　90度回転の場合
#define r45_cost 1		//迷路の重み　45度回転の場合

#define Search_all_s_num (5)	//全面探索　未知区間と既知区間の選択閾値　直線回数
#define Search_all_r_num (2)    //全面探索　未知区間と既知区間の選択閾値　旋回回数

//ダイクストラ用
#define cost_centor_wall   10 //直線用の重み
#define cost_wall_wall     14 //斜め用の重み
#define r_cost_diijkstra   40		//迷路の重み　90度回転の場合 40 60
#define r45_cost_diijkstra 20		//迷路の重み　45度回転の場合 10 30 /////////////これを更新する
    

//前壁補正のパラメータ
#define F_max 260
#define F_min 240
#define F_pow 10
#define F_cnt 100
#define F_max_time 500

//横壁距離
#define MAKE_KABE_tikai (140 + 80)
#define MAKE_KABE_tooi (140 - 80)


#endif