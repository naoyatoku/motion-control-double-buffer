#pragma once

// ---- 割り込み禁止（ごく短い間だけ使う） ----
// 使い方:
//   const unsigned char mask = get_imask();   // 今の状態を覚える
//   set_imask(IMASK_ALL);                     // 止める
//   ...
//   set_imask(mask);                          // 元に戻す（もともと止まっていたら、止まったまま）
//
// 下の中身は PC のテスト用で、設定した値を覚えて返すだけ。割り込みは止まらない。
// 実機では必ず、下の3つの関数を消して、プロジェクトの get_imask() / set_imask() の宣言を include する。
// 差し替える set_imask() は、別ファイルの普通の関数か、"memory" を指定したアセンブラにすること
// （コンパイラが、前後の読み書きを set_imask() の外へ動かさないように）。
const unsigned char IMASK_ALL = 15;   // 全部止めるときの値。プロジェクトの set_imask() に合わせること

inline volatile unsigned char& imask_value() {   // 覚えておく場所（0 = 止めていない）
    static volatile unsigned char value = 0;
    return value;
}
inline unsigned char get_imask() { return imask_value(); }
inline void          set_imask(unsigned char mask) { imask_value() = mask; }
