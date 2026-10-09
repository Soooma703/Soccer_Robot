#pragma once

#include <string>
#include <vector>
#include <memory>
#include <ctime>
#include <fstream>
#include <algorithm>
#include <iostream>
#include <assert.h>
#include <stdio.h>
#include <direct.h>

namespace Config
{
	class Element
	{
	public:
		// コンストラクタ
		Element(const std::string &key, const std::string &value, const std::string &comment);

		// ソートで使うオペレータ
		bool operator<(const Element& right);

		// ソートで使うオペレータ
		bool operator>(const Element& right);

		// キー名を返す
		std::string getKey();

		// 値を返す
		std::string getValue();

		// コメントを返す
		std::string getComment();

	private:
		std::string key;
		std::string value;
		std::string comment;
	};


	class Section {

	public:
		// コンストラクタ
		Section(const std::string &name);

		// ソートで使うオペレータ
		bool operator<(const Section& right);

		// ソートで使うオペレータ
		bool operator>(const Section& right);

		// Sectionに含まれているkeyがあれば返す
		Element* getElement(const std::string &key);

		// Sectionに含まれているkeyがあれば削除する
		void deleteElement(const std::string &key);

		// 文字列型のElementを追加する
		void setKeyValueComment(const std::string &key, const std::string &value, const std::string &comment);

		// 浮動小数点型のElementを追加する（文字列にキャストして保存される）
		void setKeyValueComment(const std::string &key, const float &value, const std::string &comment);

		// 整数型のElementを追加する（文字列にキャストして保存される）
		void setKeyValueComment(const std::string &key, const int &value, const std::string &comment);

		// Section名を返す
		std::string getSectionName();

		// Sectionに含まれているElementsを返す
		std::vector<Element> getElements();

	private:
		std::string sectionName;
		std::vector<Element> elements;
	};

	class Manager
	{
	public:

		// 指定したIniファイルを開くs
		Manager(const std::string &path, const std::string &filename, bool noread = false);

		// 指定したIniファイルを保存する. log = trueの場合はlog_dirに日付のpostfixをつけて保存する。
		void saveToFile(bool log = false);

		// Elementの存在を確認する
		bool exists(const std::string &sectionName, const std::string &key);

		// 文字列型のElementを取得する
		std::string getStr(const std::string &sectionName, const std::string &key);

		// 整数型のElementを取得する
		int getInt(const std::string &sectionName, const std::string &key);

		// 浮動小数点型のElementを取得する
		float getFloat(const std::string &sectionName, const std::string &key);

		// 文字列型のElementを取得する
		std::string find_or_init(const std::string &sectionName, const std::string &key, std::string initialValue, const std::string &comment, bool overwrite = false);

		// 整数型のElementを取得する
		int find_or_init(const std::string &sectionName, const std::string &key, int initialValue, const std::string &comment, bool overwrite = false);

		// 浮動小数点型のElementを取得する
		float find_or_init(const std::string &sectionName, const std::string &key, float initialValue, const std::string &comment, bool overwrite = false);

	private:
		// 浮動小数点型のElementを追加する
		void set(const std::string &section, const std::string &key, const float &value, const std::string &comment);

		// 整数型のElementを追加する
		void set(const std::string &section, const std::string &key, const int &value, const std::string &comment);

		// 文字列型のElementを追加する
		void set(const std::string &section, const std::string &key, const std::string &value, const std::string &comment);

		// iniファイルのパス
		std::string filepath;
		// iniファイル名
		std::string filename;

		// iniファイル内のデータ
		std::vector<Section> sections;

		// 現在日時を返す
		std::string datetime();

		// dirの存在を確実にする
		void createDir(const std::string &dir);

		// Sectionの名前のクラスを返す
		Section* getSection(const std::string &name);
	};
}
