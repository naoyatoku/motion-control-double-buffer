#pragma once

// container<Base, N>
//   バッファの中に、Base の派生クラスのオブジェクトを N 個まで並べ、番号で引く（ヒープは使わない）。
//   お手元のプロジェクトの container（Downloads\container.cpp）のコピー。
//   今のプロジェクトの container と入れ替えられるように、既存の関数の名前・引数・動きは変えず、
//   足すだけにしてある:
//     [追加] バッファを「先頭とバイト数」で渡す init() と、そのためのコンストラクタ、既定コンストラクタ
//            （プールの一部を渡すときや、コンストラクタが走らない NOLOAD に置くとき用）
//     [追加] capacity()、can_create<T>()（作る前に入るかを調べる）、data()（次に書き込める位置）
//     [追加] emplace_back<T>()（番号を指定せずに最後の要素の次に作る）、back()（最後の要素）、
//            end_index()（最後の要素の番号。1個もなければ -1）
//     [変更] ループの int を std::size_t に（符号の比較の警告を消すため。動きは同じ）
//     [変更] buf_ と cap_ に既定値（既存のコンストラクタはこれまでどおり設定する）
//     [変更] 配列を渡すコンストラクタの本体を空に（C++11 で通すため。ptr_ は既定値で 0 になる）
//   _Assert は元のまま、プロジェクトのものを使う（このファイルでは定義しない）。
//   バッファの先頭は、入れる型のアライメント（8 バイトなど）にそろえておくこと。

#include <cstddef>
#include <new>
#include <type_traits>
#include <utility>

template <class Base, std::size_t N>
class container {
public:
    // バッファは配列そのものを渡す（サイズは自動で決まる）
    // [変更] 本体を空にした（C++11 の constexpr コンストラクタは本体に文を書けない）。
    //        ptr_ は宣言の既定値 {} で、すべて 0 になる（元の for 文と同じ）
    template <std::size_t M>
    constexpr explicit container(unsigned char (&buf)[M]) : buf_(buf), cap_(M) {}

	// [追加] 先頭とバイト数で渡す
    container(unsigned char* buf, std::size_t cap) { init(buf, cap); }
	// [追加] バッファは後で init() で渡す
    container() = default;

	// [追加] バッファを渡し直す。中身は空になる（デストラクタは呼ばない。clear() を先に呼ぶこと）
    void init(unsigned char* buf, std::size_t cap) {
        buf_  = buf;
        cap_  = cap;
        used_ = 0;
		for(std::size_t i=0 ; i < N ; ++i)	{	ptr_[i]=0;	}
    }

    // 起動時に要素ごとに一度だけ呼ぶ
    template <class T, class... Args>
    T& create(std::size_t i, Args&&... args) {
        static_assert(std::is_base_of<Base, T>::value, "T must derive from Base");
        // 型ごとのアライメント境界に切り上げ
        std::size_t off = (used_ + alignof(T) - 1) & ~(alignof(T) - 1);
		//				^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
		//					オブジェクトのアラインにあった直近のアドレスを選択する。
		_Assert( off + sizeof(T) <= cap_ , "disco::container : create() : overflow ");
        used_ = off + sizeof(T);
		//toku仮に、thisポインタをptr_に設定してしまいます。コンストラクタがthisを保存していしまうことがある。
		ptr_[i] = (T*)(buf_ + off);
        T* p = new (buf_ + off) T(std::forward<Args>(args)...);   // placement new（ヒープは使わない）
		//--------------------------------------------------------------------------------------------------------
		//	BaseとTの先頭が一致している必要があります。多重継承の場合にBaseを先頭になるようにしてください。（前提）
		//	axisのコンストラクタは、thisから、この配列のBaseポインタインデックスを参照するものがあります。
		//	↓これはその前提のチェックです。
		//--------------------------------------------------------------------------------------------------------
		_Assert( p == ptr_[i] ,"container::new generated deffernt pointer(bef[0x%x] aft[0x%x])" , ptr_[i] , p);
		//--------------------------------------------------------------------------------------------------------
        ptr_[i] = p;			//ポインタ管理です。
        return *p;
    }

	// [追加] 番号を指定せずに、最後の要素の次に作る（途中の空き番号は埋めない）
    template <class T, class... Args>
    T& emplace_back(Args&&... args) {
        const std::size_t n = static_cast<std::size_t>(end_index() + 1);
		_Assert( n < N , "disco::container : emplace_back() : full ");
        return create<T>(n, std::forward<Args>(args)...);
    }

	// [追加] 今の空きに T が入るか（create() の前に調べる用）
    template <class T>
    bool can_create() const {
        const std::size_t off = (used_ + alignof(T) - 1) & ~(alignof(T) - 1);
        return off + sizeof(T) <= cap_;
    }

	//-----------------------------------------------------------------
	//		アクセサ
	//-----------------------------------------------------------------
    Base&       operator[](std::size_t i)       {
		_Assert(ptr_[i] != 0 , "disco::container : ptr_[%d] is not exist" , i);
		return *ptr_[i];
	}
    const Base& operator[](std::size_t i) const {
		_Assert(ptr_[i] != 0 , "disco::container : ptr_[%d] is not exist" , i);
		return *ptr_[i];
	}
	// [追加] 最後の要素の番号（1個もなければ -1）
    int end_index() const {
        int i = static_cast<int>(N) - 1;
        while (i >= 0 && ptr_[i] == 0) { --i; }
        return i;
    }
	// [追加] 最後の要素（番号が一番大きいもの）。1個もないときは _Assert で止まる
    Base& back() {
        const int i = end_index();
		_Assert( i >= 0 , "disco::container : back() : empty ");
        return *ptr_[i];
    }
    const Base& back() const {
        const int i = end_index();
		_Assert( i >= 0 , "disco::container : back() : empty ");
        return *ptr_[i];
    }
	const Base* ptr(int i)const{	return ptr_[i];	}
    static constexpr std::size_t size() { return N; }
    std::size_t used() const { return used_; }   // 容量チューニング用
    std::size_t capacity() const { return cap_; }   // [追加] バッファのバイト数
    unsigned char* data() const { return buf_ + used_; }   // [追加] 次に書き込める位置（使用中の分の後ろ。残りは capacity() - used()）

	Base* const* base_adr()const{	return ptr_;	}			//ベースアドレスを返します。

	//全要素を消す
	void clear() {
		for( std::size_t i = 0 ; i < N ; ++ i){
			if(ptr_[i]!=0) {
				ptr_[i]-> ~Base();		//deleteできないので、
				ptr_[i] = 0;
			}
		}
		used_=0;
	}

	//-----------------------------------------------------------------
    //	イテレータと全要素に対する操作等の対応
	//-----------------------------------------------------------------
    // 全要素への操作（テンプレートなのでラムダはインライン展開される）
    class iterator {
    public:
        explicit iterator(Base* const* p) : p_(p) {}
        Base& operator*() const { return **p_; }
        iterator& operator++() { ++p_; return *this; }
        bool operator!=(const iterator& o) const { return p_ != o.p_; }
		//ベースアドレスを取れるようにしておくか
    private:
        Base* const* p_;
    };
    iterator begin() const { return iterator(ptr_); }
    iterator end()   const { return iterator(ptr_ + N); }
	//全要素に対する操作
    template <class F>
    void for_each(F&& f) {
        for (std::size_t i = 0; i < N; ++i) {
			if(ptr_[i]!=0){
				f(*ptr_[i]);
			}//ポインタが登録されていないものは実行しません。
		}
    }

private:
    unsigned char* buf_ = nullptr;   // [変更] 既定値を足した（init() 前に使われても分かるように）
    std::size_t    cap_ = 0;
    std::size_t    used_ = 0;
    Base*          ptr_[N] = {};
};
